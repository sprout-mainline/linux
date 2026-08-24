// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2019 Linaro Limited
 * Copyright (c) 2021, AngeloGioacchino Del Regno
 *                     <angelogioacchino.delregno@somainline.org>
 * Copyright (c) 2022, Linaro Limited
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/module.h>
#include <linux/err.h>
#include <linux/string.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/bitops.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/mfd/syscon.h>
#include <linux/regulator/consumer.h>
#include <linux/clk.h>
#include <linux/nvmem-consumer.h>
#include "cpr-common.h"

struct gfx_fuse_corner_data {
	struct fuse_corner_data fcd;
};

struct cpr_corner {
	struct corner corner;
	int last_uV;
};

/**
 * struct cpr_thread_desc - per-thread CPR parameters
 * @init_voltage_step:  voltage in uV per step of the fused initial voltage
 * @init_voltage_width: bit-width of the fused initial voltage values
 * @num_fuse_corners:   number of entries in @fuse_corner_data
 * @fuse_corner_data:   per fuse corner reference data
 */
struct cpr_thread_desc {
	int		init_voltage_step;
	int		init_voltage_width;
	unsigned int	num_fuse_corners;
	struct gfx_fuse_corner_data *fuse_corner_data;
};

#define CPR_GFX_NUM_FUSE_CORNERS	4
#define CPR_GFX_NUM_FUSE_REVS		8

/**
 * struct cpr_desc - CPR controller description
 * @num_threads:          number of threads (power domains) on the controller
 * @mem_acc_threshold:    mem-acc switchover voltage in uV
 * @cpr_base_voltage:     lowest voltage in uV this rail may use
 * @cpr_max_voltage:      highest voltage in uV this rail may use
 * @vreg_step_fixed:      regulator step in uV when it cannot be queried
 * @threads:              per-thread parameters
 * @reduce_to_fuse_uV:    reduce corner ceiling to the fused voltage
 * @reduce_to_corner_uV:  reduce corner ceiling to the corner voltage
 * @oloop_adjust:         per fusing-revision-group open-loop adjustments
 * @rev_group:            fusing revision to @oloop_adjust row
 */
struct cpr_desc {
	unsigned int		num_threads;
	const int		(*oloop_adjust)[CPR_GFX_NUM_FUSE_CORNERS];
	u8			rev_group[CPR_GFX_NUM_FUSE_REVS];
	int			mem_acc_threshold;
	u32			cpr_base_voltage;
	u32			cpr_max_voltage;
	u16			vreg_step_fixed;
	const struct cpr_thread_desc **threads;
	bool			reduce_to_fuse_uV;
	bool			reduce_to_corner_uV;
};

struct cpr_drv;
struct cpr_thread {
	int			num_corners;
	int			id;
	struct cpr_corner		*corner;
	struct cpr_corner		*corners;
	struct fuse_corner	*fuse_corners;
	struct cpr_drv		*drv;
	struct gfx_fuse_corner_data *fdata;
	struct generic_pm_domain pd;
	struct device		*attached_gpu_dev;

	const struct cpr_fuse	*cpr_fuses;
	const struct cpr_thread_desc *desc;
};

struct cpr_drv {
	struct device		*dev;
	struct mutex		lock; /* protects voltage/corner state */
	struct regulator	*vreg;
	struct regmap		*tcsr;
	u32			speed_bin;
	u32			fusing_rev;
	u32			last_uV;
	int			fuse_level_set;
	unsigned int		vreg_step;

	struct cpr_thread	*threads;
	struct genpd_onecell_data cell_data;

	const struct cpr_desc	*desc;
	const struct acc_desc	*acc_desc;
};

/**
 * cpr_set_acc() - Set fuse level to the mem-acc
 * @drv: Main driver structure
 * @f:   Fuse level
 */
static void cpr_set_acc(struct cpr_drv *drv, int f)
{
	const struct acc_desc *desc = drv->acc_desc;
	const struct reg_sequence *s = desc->settings;
	int n = desc->num_regs_per_fuse;

	if (!s || f == drv->fuse_level_set)
		return;

	regmap_multi_reg_write(drv->tcsr, s + (n * f), n);
	drv->fuse_level_set = f;
}

static int cpr_pre_voltage(struct cpr_thread *thread,
			   enum voltage_change_dir dir,
			   int fuse_level)
{
	struct cpr_drv *drv = thread->drv;

	if (drv->tcsr && dir == DOWN)
		cpr_set_acc(drv, fuse_level);

	return 0;
}

static int cpr_post_voltage(struct cpr_thread *thread,
			    enum voltage_change_dir dir,
			    int fuse_level)
{
	struct cpr_drv *drv = thread->drv;

	if (drv->tcsr && dir == UP)
		cpr_set_acc(drv, fuse_level);

	return 0;
}

/**
 * cpr_commit_state() - apply the currently selected corner
 * @thread: CPR thread
 *
 * Program the mem-acc setting and the open-loop voltage for the corner the
 * thread points at, honouring the verified ordering: going down the ACC is
 * switched before the voltage, going up after it.
 *
 * Return: Zero for success or negative number on errors.
 */
static int cpr_commit_state(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	struct cpr_corner *corner = thread->corner;
	enum voltage_change_dir dir;
	int fuse_level, new_uV, ret;

	fuse_level = corner->corner.fuse_corner - &thread->fuse_corners[0];
	new_uV = corner->last_uV;

	dev_vdbg(drv->dev, "new uV: %d, last uV: %d\n", new_uV, drv->last_uV);

	/*
	 * Safety measure: if the voltage is out of the globally allowed
	 * range, then go out and warn the user. This should never happen.
	 */
	if (new_uV > drv->desc->cpr_max_voltage ||
	    new_uV < drv->desc->cpr_base_voltage) {
		dev_warn(drv->dev, "voltage (%d uV) out of range\n", new_uV);
		return -EINVAL;
	}

	if (new_uV == drv->last_uV && fuse_level == drv->fuse_level_set)
		return 0;

	dir = fuse_level > drv->fuse_level_set ? UP : DOWN;

	ret = cpr_pre_voltage(thread, dir, fuse_level);
	if (ret)
		return ret;

	ret = regulator_set_voltage(drv->vreg, new_uV, new_uV);
	if (ret) {
		int now_uV = regulator_get_voltage(drv->vreg);

		dev_err_ratelimited(drv->dev, "failed to set voltage %d: %d\n",
				    new_uV, ret);
		if (now_uV > 0)
			drv->last_uV = now_uV;
		return ret;
	}

	ret = cpr_post_voltage(thread, dir, fuse_level);
	if (ret)
		return ret;

	drv->last_uV = new_uV;

	return 0;
}

static unsigned int cpr_get_cur_perf_state(struct cpr_thread *thread)
{
	return thread->corner ? thread->corner - thread->corners + 1 : 0;
}

static int cpr_set_performance_state(struct generic_pm_domain *domain,
				     unsigned int state)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;
	struct cpr_corner *corner, *end, *old;
	int ret = 0;

	mutex_lock(&drv->lock);
	old = thread->corner;

	dev_dbg(drv->dev, "setting perf state: %u (prev state: %u)\n",
		state, cpr_get_cur_perf_state(thread));

	if (!state) {
		thread->corner = NULL;
		goto unlock;
	}

	/* The lowest performance state is 1 */
	corner = thread->corners + state - 1;
	end = &thread->corners[thread->num_corners - 1];
	if (corner > end || corner < thread->corners) {
		ret = -EINVAL;
		goto unlock;
	}

	thread->corner = corner;

	ret = cpr_commit_state(thread);
	if (ret) {
		thread->corner = old;
		if (old && cpr_commit_state(thread))
			dev_err(drv->dev, "cannot restore the previous corner\n");
	}

unlock:
	mutex_unlock(&drv->lock);

	return ret;
}

/**
 * cpr_fuse_corner_init() - Calculate fuse corner table
 * @thread: Structure holding CPR thread-specific parameters
 *
 * Populate the fuse corner table from the fused initial voltages and
 * check them against the vdd regulator constraints.
 *
 * Return: Zero for success, negative number on error
 */
static int cpr_fuse_corner_init(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	const struct cpr_thread_desc *desc = thread->desc;
	const struct cpr_fuse *cpr_fuse = thread->cpr_fuses;
	struct gfx_fuse_corner_data *gfx_fdata;
	struct fuse_corner_data *fdata;
	struct fuse_corner *fuse, *prev_fuse, *end;
	int i, ret;

	/* Populate fuse_corner members */
	fuse = thread->fuse_corners;
	prev_fuse = &fuse[0];
	end = &fuse[desc->num_fuse_corners - 1];
	gfx_fdata = thread->fdata;

	for (i = 0; fuse <= end; fuse++, cpr_fuse++, i++, gfx_fdata++) {
		fdata = &gfx_fdata->fcd;

		ret = cpr_populate_fuse_common(drv->dev, fdata, cpr_fuse,
					       fuse, drv->vreg_step,
					       desc->init_voltage_width,
					       desc->init_voltage_step);
		if (ret)
			return ret;

		/* Re-check if corner voltage range is supported by regulator */
		ret = cpr_check_vreg_constraints(drv->dev, drv->vreg, fuse);
		if (ret)
			return ret;

		/* Open-loop voltages must not decrease with the corner */
		if (fuse->uV < prev_fuse->uV)
			fuse->uV = prev_fuse->uV;

		prev_fuse = fuse;

		dev_dbg(drv->dev, "fuse corner %d: [%d %d %d]\n",
			i, fuse->min_uV, fuse->uV, fuse->max_uV);
	}

	return 0;
}

static void cpr3_restrict_corner(struct cpr_corner *corner, int threshold,
				 int hysteresis, int step)
{
	if (threshold > corner->corner.min_uV && threshold <= corner->corner.max_uV) {
		if (corner->corner.uV >= threshold) {
			corner->corner.min_uV = max(corner->corner.min_uV,
						    threshold - hysteresis);
			if (corner->corner.min_uV > corner->corner.uV)
				corner->corner.uV = corner->corner.min_uV;
		} else {
			corner->corner.max_uV = threshold;
			corner->corner.max_uV -= step;
		}
	}
}

/*
 * Build the per-corner voltage table: walk the consumer OPPs, interpolate
 * the open-loop voltage between the surrounding fuse corners and apply the
 * per-corner adjustments.
 */
static int cpr3_corner_init(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	const struct cpr_desc *desc = drv->desc;
	struct fuse_corner *fuse, *prev_fuse;
	struct cpr_corner *corner, *prev_corner, *end;
	struct corner_data *cdata;
	const struct fuse_corner_data *fdata;
	struct dev_pm_opp *opp;
	unsigned long freq;
	unsigned int fnum, fc;
	int i, level;

	corner = thread->corners;
	prev_corner = &thread->corners[0];
	end = &corner[thread->num_corners - 1];

	cdata = devm_kcalloc(drv->dev, thread->num_corners,
			     sizeof(struct corner_data), GFP_KERNEL);
	if (!cdata)
		return -ENOMEM;

	for (level = 1; level <= thread->num_corners; level++) {
		opp = dev_pm_opp_find_level_exact(&thread->pd.dev, level);
		if (IS_ERR(opp))
			return -EINVAL;

		fc = cpr_get_fuse_corner(opp, thread->id);
		if (fc == 0) {
			fc = cpr_get_fuse_corner(opp, 0);
			if (fc == 0) {
				dev_err(drv->dev, "qcom,opp-fuse-level is missing (%d)\n",
					level);
				dev_pm_opp_put(opp);
				return -EINVAL;
			}
		}
		fnum = fc - 1;

		freq = cpr_get_opp_hz_for_req(opp, thread->attached_gpu_dev);
		if (!freq) {
			thread->num_corners = max(level - 1, 0);
			end = &thread->corners[thread->num_corners - 1];
			dev_pm_opp_put(opp);
			break;
		}

		cdata[level - 1].fuse_corner = fnum;
		cdata[level - 1].freq = freq;

		fuse = &thread->fuse_corners[fnum];
		if (freq > fuse->max_freq)
			fuse->max_freq = freq;

		dev_dbg(drv->dev, "freq: %lu level: %u fuse level: %u\n",
			freq, dev_pm_opp_get_level(opp) - 1, fnum);
		dev_pm_opp_put(opp);

		/* The algorithm below needs an ascending frequency table */
		if (level > 1 && cdata[level - 2].freq > freq) {
			dev_err(drv->dev, "frequency table not in ascending order\n");
			return -EINVAL;
		}
	}

	if (thread->num_corners < 2) {
		dev_err(drv->dev, "need at least 2 OPPs to use CPR\n");
		return -EINVAL;
	}

	for (i = 0; corner <= end; corner++, i++) {
		fnum = cdata[i].fuse_corner;
		fdata = &thread->fdata[fnum].fcd;
		fuse = &thread->fuse_corners[fnum];
		prev_fuse = fnum ? &thread->fuse_corners[fnum - 1] : NULL;

		corner->corner.fuse_corner = fuse;
		corner->corner.freq = cdata[i].freq;
		corner->corner.uV = fuse->uV;

		/*
		 * Interpolate the open-loop voltage between the surrounding
		 * fuse corners for the corners that sit between them.
		 */
		if (prev_fuse)
			corner->corner.uV = cpr_interpolate(&corner->corner,
							    drv->vreg_step, fdata);


		corner->corner.max_uV = fuse->max_uV;
		corner->corner.min_uV = fuse->min_uV;
		corner->corner.uV = clamp(corner->corner.uV,
					  corner->corner.min_uV,
					  corner->corner.max_uV);

		/* Open-loop voltages must not decrease with the corner */
		if (corner->corner.uV < prev_corner->corner.uV)
			corner->corner.uV = prev_corner->corner.uV;

		corner->last_uV = corner->corner.uV;

		/*
		 * Adjust per-corner floor and ceiling voltages so that they
		 * do not overlap the Memory Accelerator (mem-acc) threshold
		 * voltage.
		 */
		if (desc->mem_acc_threshold)
			cpr3_restrict_corner(corner, desc->mem_acc_threshold,
					     0, drv->vreg_step);

		dev_dbg(drv->dev, "corner %d: [%d %d %d] freq %llu fuse %u\n",
			i, corner->corner.min_uV, corner->corner.uV,
			corner->corner.max_uV, cdata[i].freq, fnum);

		prev_corner = corner;
	}

	return 0;
}

/*
 * Per fuse-corner open-loop voltage adjustments, keyed by the fusing
 * revision (downstream qcom,cpr-open-loop-voltage-fuse-adjustment):
 * rows: fusing rev 0, revs 1-2, revs 3+.
 */
static const int msm8996_gfx_oloop_adjust[][CPR_GFX_NUM_FUSE_CORNERS] = {
	{      0,      0,  30000, -10000 },
	{ -30000, -30000,      0, -10000 },
	{ -70000,      0,      0,      0 },
};

/*
 * The downstream MSM8996pro adjustment table is malformed (five values per
 * fusing revision for a four-fuse-corner rail, so the parser consumed it as
 * a flat stream); these are the values it evidently intended: an adjustment
 * for fusing revision 0, nothing for the later revisions.
 */
static const int msm8996pro_gfx_oloop_adjust[][CPR_GFX_NUM_FUSE_CORNERS] = {
	{ -45000,      0,      0, -25000 },
	{      0,      0,      0,      0 },
};

static const struct cpr_thread_desc msm8996_gfx_thread_gfx = {
	.init_voltage_step = 10000,
	.init_voltage_width = 5,
	.num_fuse_corners = 4,
	.fuse_corner_data = (struct gfx_fuse_corner_data[]){
		/* fuse corner 0 */
		{
		.fcd = {
			.ref_uV = 670000,
			.max_uV = 670000,
			.min_uV = 520000,
			.range_uV = 70000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 1 */
		{
		.fcd = {
			.ref_uV = 745000,
			.max_uV = 745000,
			.min_uV = 520000,
			.range_uV = 75000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 2 */
		{
		.fcd = {
			.ref_uV = 905000,
			.max_uV = 905000,
			.min_uV = 520000,
			.range_uV = 90000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 3 */
		{
		.fcd = {
			.ref_uV = 1015000,
			.max_uV = 1015000,
			.min_uV = 520000,
			.range_uV = 100000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
	},

};

static const struct cpr_desc msm8996_gfx_cpr_desc = {
	.num_threads = 1,
	.cpr_base_voltage = 400000,
	.cpr_max_voltage = 1015000,
	.vreg_step_fixed = 5000,
	.mem_acc_threshold = 745000,
	.oloop_adjust = msm8996_gfx_oloop_adjust,
	.rev_group = { 0, 1, 1, 2, 2, 2, 2, 2 },
	.reduce_to_corner_uV = true,
	.threads = (const struct cpr_thread_desc *[]) {
		&msm8996_gfx_thread_gfx,
	},
};

/*
 * GFX mem-acc: one selector bit at TCSR offset 0x4 (0x7af004), asserted for
 * the low-voltage fuse corners (below the 745/825 mV threshold), cleared
 * above it. The register offset is relative to the syscon base 0x7af000.
 */
static const struct reg_sequence msm8996_gfx_acc_settings[] = {
	{ 0x4, 0x1 },	/* fuse corner 0 */
	{ 0x4, 0x1 },	/* fuse corner 1 */
	{ 0x4, 0x0 },	/* fuse corner 2 */
	{ 0x4, 0x0 },	/* fuse corner 3 */
};

static const struct acc_desc msm8996_gfx_acc_desc = {
	.settings = msm8996_gfx_acc_settings,
	.num_regs_per_fuse = 1,
};

static const struct cpr_acc_desc msm8996_gfx_cpr_acc_desc = {
	.cpr_desc = &msm8996_gfx_cpr_desc,
	.acc_desc = &msm8996_gfx_acc_desc,
};

static const struct cpr_thread_desc msm8996pro_gfx_thread_gfx = {
	.init_voltage_step = 10000,
	.init_voltage_width = 5,
	.num_fuse_corners = 4,
	.fuse_corner_data = (struct gfx_fuse_corner_data[]){
		/* fuse corner 0 */
		{
		.fcd = {
			.ref_uV = 670000,
			.max_uV = 670000,
			.min_uV = 520000,
			.range_uV = 70000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 1 */
		{
		.fcd = {
			.ref_uV = 745000,
			.max_uV = 745000,
			.min_uV = 520000,
			.range_uV = 75000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 2 */
		{
		.fcd = {
			.ref_uV = 905000,
			.max_uV = 905000,
			.min_uV = 520000,
			.range_uV = 90000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
		/* fuse corner 3 */
		{
		.fcd = {
			.ref_uV = 1065000,
			.max_uV = 1065000,
			.min_uV = 520000,
			.range_uV = 100000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
		},
		},
	},
};

static const struct cpr_desc msm8996pro_gfx_cpr_desc = {
	.num_threads = 1,
	.cpr_base_voltage = 400000,
	.cpr_max_voltage = 1065000,
	.vreg_step_fixed = 5000,
	.mem_acc_threshold = 745000,
	.oloop_adjust = msm8996pro_gfx_oloop_adjust,
	.rev_group = { 0, 1, 1, 1, 1, 1, 1, 1 },
	.reduce_to_corner_uV = true,
	.threads = (const struct cpr_thread_desc *[]) {
		&msm8996pro_gfx_thread_gfx,
	},
};

static const struct cpr_acc_desc msm8996pro_gfx_cpr_acc_desc = {
	.cpr_desc = &msm8996pro_gfx_cpr_desc,
	.acc_desc = &msm8996_gfx_acc_desc,
};

static void cpr_pd_detach_dev(struct generic_pm_domain *domain,
			      struct device *dev)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;

	mutex_lock(&drv->lock);

	dev_dbg(drv->dev, "detach callback for: %s\n", dev_name(dev));
	thread->attached_gpu_dev = NULL;

	mutex_unlock(&drv->lock);
}

static int cpr_pd_attach_dev(struct generic_pm_domain *domain,
			     struct device *dev)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;
	const struct acc_desc *acc_desc = drv->acc_desc;
	int ret = 0;

	mutex_lock(&drv->lock);

	dev_dbg(drv->dev, "attach callback for: %s\n", dev_name(dev));

	/* Corners are initialized once, on the first attach */
	if (thread->attached_gpu_dev)
		goto unlock;

	thread->attached_gpu_dev = dev;

	/*
	 * Everything related to (virtual) corners has to be initialized
	 * here, when attaching to the power domain, since the highest
	 * frequency associated with each fuse corner is only known once
	 * the consumer OPP table is available.
	 */
	ret = dev_pm_opp_get_opp_count(&thread->pd.dev);
	if (ret < 0) {
		dev_err(drv->dev, "could not get OPP count\n");
		thread->attached_gpu_dev = NULL;
		goto unlock;
	}
	thread->num_corners = ret;

	thread->corners = devm_kcalloc(drv->dev, thread->num_corners,
				       sizeof(*thread->corners), GFP_KERNEL);
	if (!thread->corners) {
		ret = -ENOMEM;
		goto unlock;
	}

	ret = cpr3_corner_init(thread);
	if (ret)
		goto unlock;

	if (acc_desc->config)
		regmap_multi_reg_write(drv->tcsr, acc_desc->config,
				       acc_desc->num_regs_per_fuse);

	/* Enable ACC if required */
	if (acc_desc->enable_mask)
		regmap_update_bits(drv->tcsr, acc_desc->enable_reg,
				   acc_desc->enable_mask,
				   acc_desc->enable_mask);

	dev_dbg(drv->dev, "initialized with %u OPPs\n", thread->num_corners);

unlock:
	mutex_unlock(&drv->lock);

	return ret;
}

/*
 * The GFX rail fuses only the per-corner initial voltages: there are no
 * ring oscillator or quotient fuses to name.
 */
static const struct cpr_fuse *cpr_get_gfx_fuses(struct device *dev,
						unsigned int num_fuse_corners)
{
	struct cpr_fuse *fuses;
	unsigned int i;

	fuses = devm_kcalloc(dev, num_fuse_corners, sizeof(*fuses),
			     GFP_KERNEL);
	if (!fuses)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < num_fuse_corners; i++) {
		fuses[i].init_voltage = devm_kasprintf(dev, GFP_KERNEL,
						       "cpr_init_voltage%d",
						       i + 1);
		if (!fuses[i].init_voltage)
			return ERR_PTR(-ENOMEM);
	}

	return fuses;
}

/**
 * cpr_thread_init() - Initialize CPR thread related parameters
 * @drv: Main driver structure
 * @tid: Thread ID
 *
 * Return: Zero for success, negative number on error
 */
static int cpr_thread_init(struct cpr_drv *drv, int tid)
{
	const struct cpr_desc *desc = drv->desc;
	const struct cpr_thread_desc *tdesc = desc->threads[tid];
	struct cpr_thread *thread = &drv->threads[tid];
	int ret;

	struct gfx_fuse_corner_data *fdata;
	int rev_group, i;

	thread->id = tid;
	thread->drv = drv;
	thread->desc = tdesc;

	/*
	 * The open-loop voltage adjustments depend on the fusing revision;
	 * apply them to a copy of the reference data.
	 */
	fdata = devm_kmemdup(drv->dev, tdesc->fuse_corner_data,
			     tdesc->num_fuse_corners * sizeof(*fdata),
			     GFP_KERNEL);
	if (!fdata)
		return -ENOMEM;

	rev_group = desc->rev_group[min_t(u32, drv->fusing_rev,
					  CPR_GFX_NUM_FUSE_REVS - 1)];
	for (i = 0; i < tdesc->num_fuse_corners; i++)
		fdata[i].fcd.volt_oloop_adjust =
			desc->oloop_adjust[rev_group][i];

	thread->fdata = fdata;
	thread->fuse_corners = devm_kcalloc(drv->dev,
					    tdesc->num_fuse_corners,
					    sizeof(*thread->fuse_corners),
					    GFP_KERNEL);
	if (!thread->fuse_corners)
		return -ENOMEM;

	thread->cpr_fuses = cpr_get_gfx_fuses(drv->dev,
					      tdesc->num_fuse_corners);
	if (IS_ERR(thread->cpr_fuses))
		return PTR_ERR(thread->cpr_fuses);

	ret = cpr_fuse_corner_init(thread);
	if (ret)
		return ret;

	thread->pd.name = devm_kasprintf(drv->dev, GFP_KERNEL,
					 "%s_thread%d",
					 drv->dev->of_node->full_name,
					 thread->id);
	if (!thread->pd.name)
		return -EINVAL;

	thread->pd.attach_dev = cpr_pd_attach_dev;
	thread->pd.detach_dev = cpr_pd_detach_dev;

	thread->pd.set_performance_state = cpr_set_performance_state;
	thread->pd.flags = GENPD_FLAG_ALWAYS_ON;

	drv->cell_data.domains[tid] = &thread->pd;

	ret = pm_genpd_init(&thread->pd, NULL, false);
	if (ret)
		return ret;

	return 0;
}

static int cpr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cpr_drv *drv;
	const struct cpr_desc *desc;
	const struct cpr_acc_desc *data;
	struct device_node *np;
	unsigned int i;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data || !data->cpr_desc)
		return -EINVAL;

	desc = data->cpr_desc;

	if (!data->acc_desc)
		return -EINVAL;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->dev = dev;
	drv->desc = desc;
	drv->threads = devm_kcalloc(dev, desc->num_threads,
				    sizeof(*drv->threads), GFP_KERNEL);
	if (!drv->threads)
		return -ENOMEM;

	drv->cell_data.num_domains = desc->num_threads;
	drv->cell_data.domains = devm_kcalloc(drv->dev,
					      drv->cell_data.num_domains,
					      sizeof(*drv->cell_data.domains),
					      GFP_KERNEL);
	if (!drv->cell_data.domains)
		return -ENOMEM;

	drv->acc_desc = data->acc_desc;
	drv->fuse_level_set = -1;

	mutex_init(&drv->lock);

	np = of_parse_phandle(dev->of_node, "acc-syscon", 0);
	if (!np)
		return -ENODEV;

	drv->tcsr = syscon_node_to_regmap(np);
	of_node_put(np);
	if (IS_ERR(drv->tcsr))
		return PTR_ERR(drv->tcsr);

	drv->vreg = devm_regulator_get(dev, "vdd");
	if (IS_ERR(drv->vreg))
		return PTR_ERR(drv->vreg);

	/* Regulators of some CPR revisions cannot report their step */
	if (desc->vreg_step_fixed)
		drv->vreg_step = desc->vreg_step_fixed;
	else
		drv->vreg_step = regulator_get_linear_step(drv->vreg);

	if (!drv->vreg_step)
		return -EINVAL;

	ret = nvmem_cell_read_variable_le_u32(dev, "cpr_fuse_revision", &drv->fusing_rev);
	if (ret)
		return ret;

	dev_dbg(dev, "Fusing revision %d\n", drv->fusing_rev);

	ret = nvmem_cell_read_variable_le_u32(dev, "cpr_speed_bin", &drv->speed_bin);
	if (ret)
		return ret;

	dev_dbg(dev, "Speed bin %d\n", drv->speed_bin);

	/* Initialize all threads */
	for (i = 0; i < desc->num_threads; i++) {
		ret = cpr_thread_init(drv, i);
		if (ret)
			return ret;
	}

	ret = of_genpd_add_provider_onecell(dev->of_node, &drv->cell_data);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, drv);

	return 0;
}

static void cpr_remove(struct platform_device *pdev)
{
	struct cpr_drv *drv = platform_get_drvdata(pdev);
	int i;

	of_genpd_del_provider(pdev->dev.of_node);

	for (i = 0; i < drv->desc->num_threads; i++)
		pm_genpd_remove(&drv->threads[i].pd);
}

static const struct of_device_id cpr3_match_table[] = {
	{ .compatible = "qcom,msm8996-cpr3-gfx", .data = &msm8996_gfx_cpr_acc_desc },
	{ .compatible = "qcom,msm8996pro-cpr3-gfx", .data = &msm8996pro_gfx_cpr_acc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, cpr3_match_table);

static struct platform_driver cpr3_driver = {
	.probe		= cpr_probe,
	.remove		= cpr_remove,
	.driver		= {
		.name	= "qcom-cpr3-gfx",
		.of_match_table = cpr3_match_table,
	},
};

static int __init cpr3_init(void)
{
	return platform_driver_register(&cpr3_driver);
}
arch_initcall(cpr3_init);

static void __exit cpr3_exit(void)
{
	platform_driver_unregister(&cpr3_driver);
}
module_exit(cpr3_exit);

MODULE_DESCRIPTION("MSM8996 GFX Core Power Reduction (CPR3) driver");
MODULE_LICENSE("GPL v2");
