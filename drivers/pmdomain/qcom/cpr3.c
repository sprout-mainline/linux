// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2019 Linaro Limited
 * Copyright (c) 2021, AngeloGioacchino Del Regno
 *                     <angelogioacchino.delregno@somainline.org>
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_device.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <soc/qcom/cpr.h>

#include "cpr-common.h"

#define CPR3_RO_COUNT				16
#define CPR3_RO_MASK				GENMASK(CPR3_RO_COUNT - 1, 0)

/* CPR3 registers */
#define CPR3_REG_CPR_VERSION			0x0
#define CPRH_CPR_VERSION_4P5			0x40050000

#define CPR3_REG_CPR_CTL			0x4
#define CPR3_CPR_CTL_LOOP_EN_MASK		BIT(0)
#define CPR3_CPR_CTL_IDLE_CLOCKS_MASK		GENMASK(5, 1)
#define CPR3_CPR_CTL_COUNT_MODE_MASK		GENMASK(7, 6)
 #define CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_MIN	0
 #define CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_MAX	1
 #define CPR3_CPR_CTL_COUNT_MODE_STAGGERED		2
 #define CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_AGE	3
#define CPR3_CPR_CTL_COUNT_REPEAT_MASK		GENMASK(31, 9)

#define CPR3_REG_CPR_STATUS			0x8
#define CPR3_CPR_STATUS_BUSY_MASK		BIT(0)

/*
 * This register is not present on controllers that support HW closed-loop
 * except CPR4 APSS controller.
 */
#define CPR3_REG_CPR_TIMER_AUTO_CONT		0xC

#define CPR3_REG_CPR_STEP_QUOT			0x14
#define CPR3_CPR_STEP_QUOT_MIN_MASK		GENMASK(5, 0)
#define CPR3_CPR_STEP_QUOT_MAX_MASK		GENMASK(11, 6)
#define CPRH_DELTA_QUOT_STEP_FACTOR		4

#define CPR3_REG_GCNT(ro)			(0xA0 + 0x4 * (ro))
#define CPR3_REG_SENSOR_OWNER(sensor)		(0x200 + 0x4 * (sensor))

#define CPR3_REG_CONT_CMD			0x800
#define CPR3_CONT_CMD_ACK			0x1
#define CPR3_CONT_CMD_NACK			0x0

#define CPR3_REG_THRESH(thread)			(0x808 + 0x440 * (thread))
#define CPR3_THRESH_CONS_DOWN_MASK		GENMASK(3, 0)
#define CPR3_THRESH_CONS_UP_MASK		GENMASK(7, 4)
#define CPR3_THRESH_DOWN_THRESH_MASK		GENMASK(12, 8)
#define CPR3_THRESH_UP_THRESH_MASK		GENMASK(17, 13)

#define CPR3_REG_RO_MASK(thread)		(0x80C + 0x440 * (thread))

#define CPR3_REG_RESULT0(thread)		(0x810 + 0x440 * (thread))
#define CPR3_RESULT0_BUSY_MASK			BIT(0)
#define CPR3_RESULT0_STEP_DN_MASK		BIT(1)
#define CPR3_RESULT0_STEP_UP_MASK		BIT(2)
#define CPR3_RESULT0_ERROR_STEPS_MASK		GENMASK(7, 3)
#define CPR3_RESULT0_ERROR_MASK			GENMASK(19, 8)
#define CPR3_RESULT0_NEG_MASK			BIT(20)

#define CPR3_REG_RESULT1(thread)		(0x814 + 0x440 * (thread))
#define CPR3_RESULT1_QUOT_MIN_MASK		GENMASK(11, 0)
#define CPR3_RESULT1_QUOT_MAX_MASK		GENMASK(23, 12)
#define CPR3_RESULT1_RO_MIN_MASK		GENMASK(27, 24)
#define CPR3_RESULT1_RO_MAX_MASK		GENMASK(31, 28)

#define CPR3_REG_RESULT2(thread)		(0x818 + 0x440 * (thread))
#define CPR3_RESULT2_STEP_QUOT_MIN_MASK		GENMASK(5, 0)
#define CPR3_RESULT2_STEP_QUOT_MAX_MASK		GENMASK(11, 6)
#define CPR3_RESULT2_SENSOR_MIN_MASK		GENMASK(23, 16)
#define CPR3_RESULT2_SENSOR_MAX_MASK		GENMASK(31, 24)

#define CPR3_REG_IRQ_EN				0x81C
#define CPR3_REG_IRQ_CLEAR			0x820
#define CPR3_REG_IRQ_STATUS			0x824
#define CPR3_IRQ_UP				BIT(3)
#define CPR3_IRQ_MID				BIT(2)
#define CPR3_IRQ_DOWN				BIT(1)
#define CPR3_IRQ_ALL				(CPR3_IRQ_UP | CPR3_IRQ_MID | CPR3_IRQ_DOWN)

#define CPR3_REG_TARGET_QUOT(thread, ro)	(0x840 + 0x440 * (thread) + 0x4 * (ro))

/* CPR4 controller specific registers and bit definitions */
#define CPR4_REG_CPR_TIMER_CLAMP			0x10
#define CPR4_CPR_TIMER_CLAMP_THREAD_AGGREGATION_EN	BIT(27)

#define CPR4_REG_MISC				0x700
#define CPR4_MISC_RESET_STEP_QUOT_LOOP_EN	BIT(2)
#define CPR4_MISC_THREAD_HAS_ALWAYS_VOTE_EN	BIT(3)

#define CPR4_REG_SAW_ERROR_STEP_LIMIT		0x7A4
#define CPR4_SAW_ERROR_STEP_LIMIT_UP_MASK	GENMASK(4, 0)
#define CPR4_SAW_ERROR_STEP_LIMIT_UP_SHIFT	0
#define CPR4_SAW_ERROR_STEP_LIMIT_DN_MASK	GENMASK(9, 5)
#define CPR4_SAW_ERROR_STEP_LIMIT_DN_SHIFT	5

#define CPR4_REG_MARGIN_TEMP_CORE_TIMERS			0x7A8
#define CPR4_MARGIN_TEMP_CORE_TIMERS_SETTLE_VOLTAGE_COUNT_MASK	GENMASK(28, 18)
#define CPR4_MARGIN_TEMP_CORE_TIMERS_SETTLE_VOLTAGE_COUNT_SHFT	18

#define CPR4_REG_MARGIN_ADJ_CTL				0x7F8
#define CPR4_MARGIN_ADJ_HW_CLOSED_LOOP_EN		BIT(4)
#define CPR4_MARGIN_ADJ_PER_RO_KV_MARGIN_EN		BIT(7)
#define CPR4_MARGIN_ADJ_PMIC_STEP_SIZE_MASK		GENMASK(16, 12)
#define CPR4_MARGIN_ADJ_PMIC_STEP_SIZE_SHIFT		12

#define CPR4_REG_CPR_MASK_THREAD(thread)		(0x80C + 0x440 * (thread))
#define CPR4_CPR_MASK_THREAD_DISABLE_THREAD		BIT(31)
#define CPR4_CPR_MASK_THREAD_RO_MASK4THREAD_MASK	GENMASK(15, 0)

/* CPRh controller specific registers and bit definitions */
#define __CPRH_REG_CORNER(rbase, tbase, tid, cnum) (rbase + (tbase * tid) + (0x4 * cnum))
#define CPRH_REG_CORNER(d, t, c) __CPRH_REG_CORNER(d->reg_corner, d->reg_corner_tid, t, c)

#define CPRH_CTL_OSM_ENABLED			BIT(0)
#define CPRH_CTL_BASE_VOLTAGE_MASK		GENMASK(10, 1)
#define CPRH_CTL_BASE_VOLTAGE_SHIFT		1
#define CPRH_CTL_MODE_SWITCH_DELAY_MASK		GENMASK(24, 17)
#define CPRH_CTL_MODE_SWITCH_DELAY_SHIFT	17
#define CPRH_CTL_VOLTAGE_MULTIPLIER_MASK	GENMASK(28, 25)
#define CPRH_CTL_VOLTAGE_MULTIPLIER_SHIFT	25

#define CPRH_CORNER_INIT_VOLTAGE_MASK		GENMASK(7, 0)
#define CPRH_CORNER_FLOOR_VOLTAGE_MASK		GENMASK(15, 8)
#define CPRH_CORNER_QUOT_DELTA_MASK		GENMASK(24, 16)
#define CPRH_CORNER_RO_SEL_MASK			GENMASK(28, 25)
#define CPRH_CORNER_CPR_CL_DISABLE		BIT(29)

#define CPRH_CORNER_INIT_VOLTAGE_MAX_VALUE	255
#define CPRH_CORNER_FLOOR_VOLTAGE_MAX_VALUE	255
#define CPRH_CORNER_QUOT_DELTA_MAX_VALUE	511

enum cpr_type {
	CTRL_TYPE_CPR4,
	CTRL_TYPE_CPRH,
	CTRL_TYPE_MAX,
};

/**
 * struct cprh_vadj - speed bin specific adjustment of a corner
 * @bins:  speed bins using the adjustment
 * @level: level of the corner
 * @oloop: open-loop voltage adjustment
 * @cloop: closed-loop voltage adjustment
 */
struct cprh_vadj {
	u8 bins;
	u8 level;
	int oloop;
	int cloop;
};

/*
 * struct cpr_thread_desc - CPR Thread-specific parameters
 *
 * @controller_id:      Identifier of the CPR controller expected by the HW
 * @hw_tid:             Identifier of the CPR thread expected by the HW
 * @ro_scaling_factor:  Scaling factor for each ring oscillator entry
 * @ro_scaling_factor_common: Whether the ro_scaling_factor value is common for all fuses
 * @init_voltage_step:  Voltage in uV for number of steps read from fuse array
 * @init_voltage_width: Bit-width of the voltage read from the fuse array
 * @sensor_range_start: First sensor ID used by a thread
 * @sensor_range_end:   Last sensor ID used by a thread
 * @step_quot_init_min: Minimum achievable step quotient for this corner
 * @step_quot_init_max: Maximum achievable step quotient for this corner
 * @num_fuse_corners:   Number of valid entries in fuse_corner_data
 * @fuse_corner_data:   Parameters for calculation of each fuse corner
 * @oloop_vadj:         Per corner open-loop voltage adjustment
 * @cloop_vadj:         Per corner closed-loop voltage adjustment
 * @num_vadj:           Number of entries in @oloop_vadj and @cloop_vadj
 * @bin_vadj:           Speed bin specific exceptions to the adjustments
 * @num_bin_vadj:       Number of entries in @bin_vadj
 */
struct cpr_thread_desc {
	u8		controller_id;
	u8		hw_tid;
	const int	(*ro_scaling_factor)[CPR3_RO_COUNT];
	bool		ro_scaling_factor_common;
	int		init_voltage_step;
	int		init_voltage_width;
	u8		sensor_range_start;
	u8		sensor_range_end;
	u8		step_quot_init_min;
	u8		step_quot_init_max;
	unsigned int	num_fuse_corners;
	struct fuse_corner_data *fuse_corner_data;
	const int	*oloop_vadj;
	const int	*cloop_vadj;
	unsigned int	num_vadj;
	const struct cprh_vadj *bin_vadj;
	unsigned int	num_bin_vadj;
};

/*
 * struct cpr_desc - Driver instance-wide CPR parameters
 *
 * @cpr_type:              Type (base version) of the CPR controller
 * @num_threads:           Max. number of threads supported by this controller
 * @timer_delay_us:        Loop delay time in uS
 * @timer_updn_delay_us:   Voltage after-up/before-down delay time in uS
 * @timer_cons_up:         Wait between consecutive up requests in uS
 * @timer_cons_down:       Wait between consecutive down requests in uS
 * @up_threshold:          Generic corner up threshold
 * @down_threshold:        Generic corner down threshold
 * @idle_clocks:           CPR Sensor: idle timer in cpr clocks unit
 * @count_mode:            CPR Sensor: counting mode
 * @count_repeat:          CPR Sensor: number of times to repeat reading
 * @gcnt_us:               CPR measurement interval in uS
 * @vreg_step_fixed:       Regulator voltage per step (if vreg unusable)
 * @vreg_step_up_limit:    Num. of steps up at once before re-measuring sensors
 * @vreg_step_down_limit:  Num. of steps dn at once before re-measuring sensors
 * @vdd_settle_time_us:    Settling timer to account for one VDD supply step
 * @corner_settle_time_us: Settle time for corner switch request
 * @mem_acc_threshold:     Memory Accelerator (MEM-ACC) voltage threshold
 * @apm_threshold:         Array Power Mux (APM) voltage threshold
 * @apm_crossover:         Array Power Mux (APM) corner crossover voltage
 * @apm_hysteresis:        Hysteresis for APM V-threshold related calculations
 * @cpr_base_voltage:      Safety: Absolute minimum voltage (uV) on this CPR
 * @cpr_max_voltage:       Safety: Absolute maximum voltage (uV) on this CPR
 * @pd_throttle_val:       CPR Power Domain throttle during voltage switch
 * @threads:               Array containing "CPR Thread" specific parameters
 * @reduce_to_fuse_uV:     Reduce corner max volts (if higher) to fuse ceiling
 * @reduce_to_corner_uV:   Reduce corner max volts (if higher) to corner ceil.
 * @hw_closed_loop_en:     Enable CPR HW Closed-Loop voltage auto-adjustment
 * @reset_step_quot_loop_en: Reset the step quotient loop on every measurement
 */
struct cpr_desc {
	enum cpr_type		cpr_type;
	unsigned int		num_threads;
	unsigned int		timer_delay_us;
	u8			timer_updn_delay_us;
	u8			timer_cons_up;
	u8			timer_cons_down;
	u8			up_threshold;
	u8			down_threshold;
	u8			idle_clocks;
	u8			count_mode;
	u8			count_repeat;
	u8			gcnt_us;
	u16			vreg_step_fixed;
	u8			vreg_step_up_limit;
	u8			vreg_step_down_limit;
	u8			vdd_settle_time_us;
	u8			corner_settle_time_us;
	int			mem_acc_threshold;
	int			apm_threshold;
	int			apm_crossover;
	int			apm_hysteresis;
	u32			cpr_base_voltage;
	u32			cpr_max_voltage;
	u32			pd_throttle_val;

	const struct cpr_thread_desc **threads;
	bool reduce_to_fuse_uV;
	bool reduce_to_corner_uV;
	bool hw_closed_loop_en;
	bool reset_step_quot_loop_en;
};

struct cpr_drv;
struct cpr_thread {
	int			num_corners;
	int			id;
	bool			enabled;
	void __iomem		*base;
	struct clk		*cpu_clk;
	struct corner		*corner;
	struct corner		*corners;
	struct fuse_corner	*fuse_corners;
	struct cpr_drv		*drv;
	struct cpr_ext_data	ext_data;
	struct generic_pm_domain pd;
	struct device		*attached_cpu_dev;
	struct device		*pd_dev;
	struct work_struct	restart_work;
	bool			restarting;

	const struct cpr_fuse	*cpr_fuses;
	const struct cpr_thread_desc *desc;
};

struct cpr_drv {
	int			irq;
	unsigned int		ref_clk_khz;
	struct device		*dev;
	struct mutex		lock;
	struct regulator	*vreg;
	struct regmap		*tcsr;
	u32			gcnt;
	u32			speed_bin;
	u32			fusing_rev;
	u32			force_highest_corner;
	u32			last_uV;
	u32			cpr_hw_rev;
	u32			reg_corner;
	u32			reg_corner_tid;
	u32			reg_ctl;
	u32			reg_status;
	int			fuse_level_set;
	int			extra_corners;
	unsigned int		vreg_step;
	bool			enabled;

	struct cpr_thread	*threads;
	struct genpd_onecell_data cell_data;

	const struct cpr_desc	*desc;
	const struct acc_desc	*acc_desc;
	struct dentry		*debugfs;
};

static void cprh_corner_vadj(struct cpr_thread *thread, unsigned int level,
			     int *oloop, int *cloop)
{
	const struct cpr_thread_desc *tdesc = thread->desc;
	u32 bin = thread->drv->speed_bin;
	unsigned int i;

	*oloop = level <= tdesc->num_vadj ? tdesc->oloop_vadj[level - 1] : 0;
	*cloop = level <= tdesc->num_vadj ? tdesc->cloop_vadj[level - 1] : 0;

	for (i = 0; i < tdesc->num_bin_vadj; i++) {
		const struct cprh_vadj *v = &tdesc->bin_vadj[i];

		if (v->level == level && bin < 8 && (v->bins & BIT(bin))) {
			*oloop = v->oloop;
			*cloop = v->cloop;
		}
	}
}

static void cpr_write(struct cpr_thread *thread, u32 offset, u32 value)
{
	writel(value, thread->base + offset);
}

static u32 cpr_read(struct cpr_thread *thread, u32 offset)
{
	return readl(thread->base + offset);
}

static void
cpr_masked_write(struct cpr_thread *thread, u32 offset, u32 mask, u32 value)
{
	u32 val;

	val = readl(thread->base + offset);
	val &= ~mask;
	val |= value & mask;
	writel(val, thread->base + offset);
}

static void cpr_irq_clr(struct cpr_thread *thread)
{
	cpr_write(thread, CPR3_REG_IRQ_CLEAR, CPR3_IRQ_ALL);
}

static void cpr_irq_clr_nack(struct cpr_thread *thread)
{
	cpr_irq_clr(thread);
	cpr_write(thread, CPR3_REG_CONT_CMD, CPR3_CONT_CMD_NACK);
}

static void cpr_irq_clr_ack(struct cpr_thread *thread)
{
	cpr_irq_clr(thread);
	cpr_write(thread, CPR3_REG_CONT_CMD, CPR3_CONT_CMD_ACK);
}

static void cpr_irq_set(struct cpr_thread *thread, u32 int_bits)
{
	/* On CPR-hardened, interrupts are managed by and on firmware */
	if (thread->drv->desc->cpr_type == CTRL_TYPE_CPRH)
		return;

	cpr_write(thread, CPR3_REG_IRQ_EN, int_bits);
}

/**
 * cpr_ctl_enable() - Enable CPR thread
 * @thread:     Structure holding CPR thread-specific parameters
 */
static void cpr_ctl_enable(struct cpr_thread *thread)
{
	if (thread->drv->enabled && !thread->restarting) {
		cpr_masked_write(thread, CPR3_REG_CPR_CTL,
				 CPR3_CPR_CTL_LOOP_EN_MASK,
				 CPR3_CPR_CTL_LOOP_EN_MASK);
	}
}

/**
 * cpr_ctl_disable() - Disable CPR thread
 * @thread:     Structure holding CPR thread-specific parameters
 */
static void cpr_ctl_disable(struct cpr_thread *thread)
{
	const struct cpr_desc *desc = thread->drv->desc;

	if (desc->cpr_type != CTRL_TYPE_CPRH) {
		cpr_irq_set(thread, 0);
		cpr_irq_clr(thread);
	}

	cpr_masked_write(thread, CPR3_REG_CPR_CTL,
			 CPR3_CPR_CTL_LOOP_EN_MASK, 0);
}

/**
 * cpr_ctl_is_enabled() - Check if thread is enabled
 * @thread:     Structure holding CPR thread-specific parameters
 *
 * Return: true if the CPR is enabled, false if it is disabled.
 */
static bool cpr_ctl_is_enabled(struct cpr_thread *thread)
{
	u32 reg_val;

	reg_val = cpr_read(thread, CPR3_REG_CPR_CTL);
	return reg_val & CPR3_CPR_CTL_LOOP_EN_MASK;
}

/**
 * cpr_check_any_thread_busy() - Check if HW is done processing
 * @thread:     Structure holding CPR thread-specific parameters
 *
 * Return: true if the CPR is busy, false if it is ready.
 */
static bool cpr_check_any_thread_busy(struct cpr_thread *thread)
{
	int i;

	for (i = 0; i < thread->drv->desc->num_threads; i++)
		if (cpr_read(thread, CPR3_REG_RESULT0(i)) &
		    CPR3_RESULT0_BUSY_MASK)
			return true;

	return false;
}

static void cpr_restart_worker(struct work_struct *work)
{
	struct cpr_thread *thread = container_of(work, struct cpr_thread,
						 restart_work);
	struct cpr_drv *drv = thread->drv;
	int i;

	mutex_lock(&drv->lock);

	thread->restarting = true;
	cpr_ctl_disable(thread);
	disable_irq(drv->irq);

	mutex_unlock(&drv->lock);

	for (i = 0; i < 20; i++) {
		u32 cpr_status = cpr_read(thread, CPR3_REG_CPR_STATUS);
		u32 ctl = cpr_read(thread, CPR3_REG_CPR_CTL);

		if ((cpr_status & CPR3_CPR_STATUS_BUSY_MASK) &&
		   !(ctl & CPR3_CPR_CTL_LOOP_EN_MASK))
			break;

		udelay(10);
	}

	cpr_irq_clr(thread);

	for (i = 0; i < 20; i++) {
		u32 status = cpr_read(thread, CPR3_REG_IRQ_STATUS);

		if (!(status & CPR3_IRQ_ALL))
			break;
		udelay(10);
	}

	mutex_lock(&drv->lock);

	thread->restarting = false;
	enable_irq(drv->irq);
	cpr_ctl_enable(thread);

	mutex_unlock(&drv->lock);
}

/**
 * cpr_corner_restore() - Restore saved corner level
 * @thread: Structure holding CPR thread-specific parameters
 * @corner: Structure holding the saved corner level
 */
static void cpr_corner_restore(struct cpr_thread *thread,
			       struct corner *corner)
{
	const struct cpr_thread_desc *tdesc = thread->desc;
	struct fuse_corner *fuse = corner->fuse_corner;
	struct cpr_drv *drv = thread->drv;
	u32 ro_sel = fuse->ring_osc_idx;

	cpr_write(thread, CPR3_REG_GCNT(ro_sel), drv->gcnt);

	cpr_write(thread, CPR3_REG_RO_MASK(tdesc->hw_tid),
		  CPR3_RO_MASK & ~BIT(ro_sel));

	cpr_write(thread, CPR3_REG_TARGET_QUOT(tdesc->hw_tid, ro_sel),
		  fuse->quot - corner->quot_adjust);

	if (drv->desc->cpr_type == CTRL_TYPE_CPR4)
		cpr_masked_write(thread,
				 CPR4_REG_CPR_MASK_THREAD(tdesc->hw_tid),
				 CPR4_CPR_MASK_THREAD_DISABLE_THREAD |
				 CPR4_CPR_MASK_THREAD_RO_MASK4THREAD_MASK, 0);

	thread->corner = corner;
	corner->last_uV = corner->uV;
}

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

	if (!drv->tcsr)
		return;

	if (!s || f == drv->fuse_level_set)
		return;

	regmap_multi_reg_write(drv->tcsr, s + (n * f), n);
	drv->fuse_level_set = f;
}

/**
 * cpr_commit_state() - Set the newly requested voltage
 * @thread:     Structure holding CPR thread-specific parameters
 *
 * Return: Zero for success or negative number on errors.
 */
static int cpr_commit_state(struct cpr_thread *thread)
{
	int min_uV = 0, max_uV = 0, new_uV = 0, fuse_level = 0;
	struct cpr_drv *drv = thread->drv;
	enum voltage_change_dir dir;
	u32 next_irqmask = 0;
	int ret, i;

	/* On CPRhardened, control states are managed in firmware */
	if (drv->desc->cpr_type == CTRL_TYPE_CPRH)
		return 0;

	for (i = 0; i < drv->desc->num_threads; i++) {
		struct cpr_thread *t = &drv->threads[i];

		if (!t->corner)
			continue;

		fuse_level = max(fuse_level,
				 (int) (t->corner->fuse_corner -
				 &t->fuse_corners[0]));

		max_uV = max(max_uV, t->corner->max_uV);
		min_uV = max(min_uV, t->corner->min_uV);
		new_uV = max(new_uV, t->corner->last_uV);
	}
	dev_vdbg(drv->dev, "%s: new uV: %d, last uV: %d\n",
		 __func__, new_uV, drv->last_uV);

	/*
	 * Safety measure: if the voltage is out of the globally allowed
	 * range, then go out and warn the user.
	 * This should *never* happen.
	 */
	if (new_uV > drv->desc->cpr_max_voltage ||
	    new_uV < drv->desc->cpr_base_voltage) {
		dev_warn(drv->dev, "Voltage (%u uV) out of range.", new_uV);
		return -EINVAL;
	}

	if (new_uV == drv->last_uV || fuse_level == drv->fuse_level_set)
		goto out;

	dir = fuse_level > drv->fuse_level_set ? UP : DOWN;

	if (dir == DOWN)
		cpr_set_acc(drv, fuse_level);

	dev_vdbg(drv->dev, "setting voltage: %d\n", new_uV);

	ret = regulator_set_voltage(drv->vreg, new_uV, new_uV);
	if (ret) {
		dev_err_ratelimited(drv->dev, "failed to set voltage %d: %d\n", new_uV, ret);
		return ret;
	}

	if (dir == UP)
		cpr_set_acc(drv, fuse_level);

	drv->last_uV = new_uV;
out:
	if (new_uV > min_uV)
		next_irqmask |= CPR3_IRQ_DOWN;
	if (new_uV < max_uV)
		next_irqmask |= CPR3_IRQ_UP;

	cpr_irq_set(thread, next_irqmask);

	return 0;
}

static unsigned int cpr_get_cur_perf_state(struct cpr_thread *thread)
{
	return thread->corner ? thread->corner - thread->corners + 1 : 0;
}

/**
 * cpr_scale() - Calculate new voltage for the received direction
 * @thread: Structure holding CPR thread-specific parameters
 * @dir:    Enumeration for voltage change direction
 *
 * The CPR scales one by one: this function calculates the new
 * voltage to set when a voltage-UP or voltage-DOWN request comes
 * and stores it into the per-thread structure that gets passed.
 */
static void cpr_scale(struct cpr_thread *thread, enum voltage_change_dir dir)
{
	struct cpr_drv *drv = thread->drv;
	const struct cpr_thread_desc *tdesc = thread->desc;
	u32 val, error_steps;
	int last_uV, new_uV;
	struct corner *corner;

	if (dir != UP && dir != DOWN)
		return;

	corner = thread->corner;
	val = cpr_read(thread, CPR3_REG_RESULT0(tdesc->hw_tid));
	error_steps = FIELD_GET(CPR3_RESULT0_ERROR_STEPS_MASK, val);

	last_uV = corner->last_uV;

	if (dir == UP) {
		if (!(val & CPR3_RESULT0_STEP_UP_MASK))
			return;

		/* Calculate new voltage */
		new_uV = last_uV + drv->vreg_step;
		new_uV = min(new_uV, corner->max_uV);

		dev_vdbg(drv->dev, "[T%u] UP - new_uV=%d last_uV=%d p-state=%u st=%u\n",
			 thread->id, new_uV, last_uV,
			 cpr_get_cur_perf_state(thread), error_steps);
	} else {
		if (!(val & CPR3_RESULT0_STEP_DN_MASK))
			return;

		/* Calculate new voltage */
		new_uV = last_uV - drv->vreg_step;
		new_uV = max(new_uV, corner->min_uV);
		dev_vdbg(drv->dev, "[T%u] DOWN - new_uV=%d last_uV=%d p-state=%u st=%u\n",
			 thread->id, new_uV, last_uV,
			 cpr_get_cur_perf_state(thread), error_steps);
	}
	corner->last_uV = new_uV;
}

/**
 * cpr_irq_handler() - Handle CPR3/CPR4 status interrupts
 * @irq: Number of the interrupt
 * @dev: Pointer to the cpr_thread structure
 *
 * Handle the interrupts coming from non-hardened CPR HW as to get
 * an ok to scale voltages immediately, or to pass error status to
 * the hardware (either success/ACK or failure/NACK).
 *
 * Return: IRQ_SUCCESS for success, IRQ_NONE if the CPR is disabled.
 */
static irqreturn_t cpr_irq_handler(int irq, void *dev)
{
	struct cpr_thread *thread = dev;
	struct cpr_drv *drv = thread->drv;
	irqreturn_t ret = IRQ_HANDLED;
	int i, rc;
	enum voltage_change_dir dir = NO_CHANGE;
	u32 val;

	guard(mutex)(&drv->lock);

	val = cpr_read(thread, CPR3_REG_IRQ_STATUS);

	dev_vdbg(drv->dev, "IRQ_STATUS = 0x%x\n", val);

	if (!cpr_ctl_is_enabled(thread)) {
		dev_vdbg(drv->dev, "CPR is disabled\n");
		return IRQ_NONE;
	} else if (cpr_check_any_thread_busy(thread)) {
		cpr_irq_clr_nack(thread);
		dev_dbg(drv->dev, "CPR measurement is not ready\n");
	} else {
		/*
		 * Following sequence of handling is as per each IRQ's
		 * priority
		 */
		if (val & CPR3_IRQ_UP)
			dir = UP;
		else if (val & CPR3_IRQ_DOWN)
			dir = DOWN;

		if (dir != NO_CHANGE) {
			for (i = 0; i < drv->desc->num_threads; i++) {
				thread = &drv->threads[i];
				cpr_scale(thread, dir);
			}

			rc = cpr_commit_state(thread);
			if (rc)
				cpr_irq_clr_nack(thread);
			else
				cpr_irq_clr_ack(thread);
		} else if (val & CPR3_IRQ_MID) {
			dev_dbg(drv->dev, "IRQ occurred for Mid Flag\n");
		} else {
			dev_warn(drv->dev, "IRQ occurred for unknown flag (%#08x)\n", val);
			schedule_work(&thread->restart_work);
		}
	}

	return ret;
}

static int cpr_switch(struct cpr_drv *drv)
{
	bool enabled = false;
	int i, ret;

	if (drv->desc->cpr_type == CTRL_TYPE_CPRH)
		return 0;

	for (i = 0; i < drv->desc->num_threads && !enabled; i++)
		enabled = drv->threads[i].enabled;

	dev_vdbg(drv->dev, "%s: enabled = %d\n", __func__, enabled);

	if (enabled == drv->enabled)
		return 0;

	if (enabled) {
		ret = regulator_enable(drv->vreg);
		if (ret)
			return ret;

		drv->enabled = enabled;

		for (i = 0; i < drv->desc->num_threads; i++)
			if (drv->threads[i].corner)
				break;

		if (i < drv->desc->num_threads) {
			cpr_irq_clr(&drv->threads[i]);

			cpr_commit_state(&drv->threads[i]);
			cpr_ctl_enable(&drv->threads[i]);
		}
	} else {
		for (i = 0; i < drv->desc->num_threads && !enabled; i++)
			cpr_ctl_disable(&drv->threads[i]);

		drv->enabled = enabled;

		ret = regulator_disable(drv->vreg);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/**
 * cpr_enable() - Enables a CPR thread
 * @thread: Structure holding CPR thread-specific parameters
 *
 * Return: Zero for success or negative number on errors.
 */
static int cpr_enable(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;

	dev_dbg(drv->dev, "Enabling thread %d\n", thread->id);

	guard(mutex)(&drv->lock);

	thread->enabled = true;

	return cpr_switch(thread->drv);
}

/**
 * cpr_disable() - Disables a CPR thread
 * @thread: Structure holding CPR thread-specific parameters
 *
 * Return: Zero for success or negative number on errors.
 */
static int cpr_disable(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;

	dev_dbg(drv->dev, "Disabling thread %d\n", thread->id);

	guard(mutex)(&drv->lock);

	thread->enabled = false;

	return cpr_switch(thread->drv);
}

/**
 * cpr_configure() - Configure main HW parameters
 * @thread: Structure holding CPR thread-specific parameters
 *
 * This function configures the main CPR hardware parameters, such as
 * internal timers (and delays), sensor ownerships, activates and/or
 * deactivates cpr-threads and others, as one sequence for all of the
 * versions supported in this driver. By design, the function may
 * return a success earlier if the sequence for "a previous version"
 * has ended.
 *
 * Context: The CPR must be clocked before calling this function!
 *
 * Return: Zero for success or negative number on errors.
 */
static int cpr_configure(struct cpr_thread *thread)
{
	const struct cpr_thread_desc *tdesc = thread->desc;
	struct cpr_drv *drv = thread->drv;
	const struct cpr_desc *desc = drv->desc;
	u32 val;
	int i;

	/* Disable interrupt and CPR */
	cpr_irq_set(thread, 0);
	cpr_write(thread, CPR3_REG_CPR_CTL, 0);

	/* Init and save gcnt */
	drv->gcnt = drv->ref_clk_khz * desc->gcnt_us;
	do_div(drv->gcnt, 1000);

	/* Program the delay count for the timer */
	val = drv->ref_clk_khz * desc->timer_delay_us;
	do_div(val, 1000);

	cpr_write(thread, CPR3_REG_CPR_TIMER_AUTO_CONT, val);

	dev_dbg(drv->dev, "Timer count: %#0x (for %d us)\n", val,
		desc->timer_delay_us);

	/* Program the control register */
	val = FIELD_PREP(CPR3_CPR_CTL_IDLE_CLOCKS_MASK, desc->idle_clocks) |
	      FIELD_PREP(CPR3_CPR_CTL_COUNT_MODE_MASK, desc->count_mode) |
	      FIELD_PREP(CPR3_CPR_CTL_COUNT_REPEAT_MASK, desc->count_repeat);
	cpr_write(thread, CPR3_REG_CPR_CTL, val);

	/* Configure CPR default step quotients */
	val = FIELD_PREP(CPR3_CPR_STEP_QUOT_MIN_MASK, tdesc->step_quot_init_min) |
	      FIELD_PREP(CPR3_CPR_STEP_QUOT_MAX_MASK, tdesc->step_quot_init_max);

	cpr_write(thread, CPR3_REG_CPR_STEP_QUOT, val);

	/* Configure the CPR sensor ownership (always on thread 0) */
	for (i = tdesc->sensor_range_start; i < tdesc->sensor_range_end; i++)
		cpr_write(thread, CPR3_REG_SENSOR_OWNER(i), 0);

	/* Program Consecutive Up & Down */
	val = FIELD_PREP(CPR3_THRESH_CONS_DOWN_MASK, desc->timer_cons_down) |
	      FIELD_PREP(CPR3_THRESH_CONS_UP_MASK, desc->timer_cons_up) |
	      FIELD_PREP(CPR3_THRESH_DOWN_THRESH_MASK, desc->down_threshold) |
	      FIELD_PREP(CPR3_THRESH_UP_THRESH_MASK, desc->up_threshold);
	cpr_write(thread, CPR3_REG_THRESH(tdesc->hw_tid), val);

	/* Mask all ring oscillators for all threads initially */
	cpr_write(thread, CPR3_REG_RO_MASK(tdesc->hw_tid), CPR3_RO_MASK);

	/* HW Closed-loop control */
	cpr_masked_write(thread, CPR4_REG_MARGIN_ADJ_CTL,
			 CPR4_MARGIN_ADJ_HW_CLOSED_LOOP_EN,
			 desc->hw_closed_loop_en ?
			 CPR4_MARGIN_ADJ_HW_CLOSED_LOOP_EN : 0);

	/* Additional configuration for CPR4 and beyond */
	if (desc->cpr_type < CTRL_TYPE_CPR4)
		return 0;

	/* Disable threads initially only on non-hardened CPR4 */
	if (desc->cpr_type == CTRL_TYPE_CPR4)
		cpr_masked_write(thread, CPR4_REG_CPR_MASK_THREAD(1),
				 CPR4_CPR_MASK_THREAD_DISABLE_THREAD |
				 CPR4_CPR_MASK_THREAD_RO_MASK4THREAD_MASK,
				 CPR4_CPR_MASK_THREAD_DISABLE_THREAD |
				 CPR4_CPR_MASK_THREAD_RO_MASK4THREAD_MASK);

	if (tdesc->hw_tid > 0)
		cpr_masked_write(thread, CPR4_REG_MISC,
				 CPR4_MISC_RESET_STEP_QUOT_LOOP_EN |
				 CPR4_MISC_THREAD_HAS_ALWAYS_VOTE_EN,
				 CPR4_MISC_RESET_STEP_QUOT_LOOP_EN |
				 CPR4_MISC_THREAD_HAS_ALWAYS_VOTE_EN);
	else if (desc->reset_step_quot_loop_en)
		cpr_masked_write(thread, CPR4_REG_MISC,
				 CPR4_MISC_RESET_STEP_QUOT_LOOP_EN,
				 CPR4_MISC_RESET_STEP_QUOT_LOOP_EN);

	val = drv->vreg_step;
	do_div(val, 1000);
	cpr_masked_write(thread, CPR4_REG_MARGIN_ADJ_CTL,
			 CPR4_MARGIN_ADJ_PMIC_STEP_SIZE_MASK,
			 val << CPR4_MARGIN_ADJ_PMIC_STEP_SIZE_SHIFT);

	cpr_masked_write(thread, CPR4_REG_SAW_ERROR_STEP_LIMIT,
			 CPR4_SAW_ERROR_STEP_LIMIT_DN_MASK,
			 desc->vreg_step_down_limit <<
			 CPR4_SAW_ERROR_STEP_LIMIT_DN_SHIFT);

	cpr_masked_write(thread, CPR4_REG_SAW_ERROR_STEP_LIMIT,
			 CPR4_SAW_ERROR_STEP_LIMIT_UP_MASK,
			 desc->vreg_step_up_limit <<
			 CPR4_SAW_ERROR_STEP_LIMIT_UP_SHIFT);

	cpr_masked_write(thread, CPR4_REG_MARGIN_ADJ_CTL,
			 CPR4_MARGIN_ADJ_PER_RO_KV_MARGIN_EN,
			 CPR4_MARGIN_ADJ_PER_RO_KV_MARGIN_EN);

	if (tdesc->hw_tid > 0)
		cpr_masked_write(thread, CPR4_REG_CPR_TIMER_CLAMP,
				 CPR4_CPR_TIMER_CLAMP_THREAD_AGGREGATION_EN,
				 CPR4_CPR_TIMER_CLAMP_THREAD_AGGREGATION_EN);

	/* Settling timer to account for one VDD supply step */
	if (desc->vdd_settle_time_us > 0) {
		u32 m = CPR4_MARGIN_TEMP_CORE_TIMERS_SETTLE_VOLTAGE_COUNT_MASK;
		u32 s = CPR4_MARGIN_TEMP_CORE_TIMERS_SETTLE_VOLTAGE_COUNT_SHFT;

		cpr_masked_write(thread, CPR4_REG_MARGIN_TEMP_CORE_TIMERS,
				 m, desc->vdd_settle_time_us << s);
	}

	/* Additional configuration for CPR-hardened */
	if (desc->cpr_type != CTRL_TYPE_CPRH)
		return 0;

	/* Settling timer to account for one corner-switch request */
	if (desc->corner_settle_time_us > 0)
		cpr_masked_write(thread, drv->reg_ctl,
				 CPRH_CTL_MODE_SWITCH_DELAY_MASK,
				 desc->corner_settle_time_us <<
				 CPRH_CTL_MODE_SWITCH_DELAY_SHIFT);

	/* Base voltage and multiplier values for CPRh internal calculations */
	cpr_masked_write(thread, drv->reg_ctl,
			 CPRH_CTL_BASE_VOLTAGE_MASK,
			 (DIV_ROUND_UP(desc->cpr_base_voltage,
				       drv->vreg_step) <<
			  CPRH_CTL_BASE_VOLTAGE_SHIFT));

	cpr_masked_write(thread, drv->reg_ctl,
			 CPRH_CTL_VOLTAGE_MULTIPLIER_MASK,
			 DIV_ROUND_UP(drv->vreg_step, 1000) <<
			 CPRH_CTL_VOLTAGE_MULTIPLIER_SHIFT);

	return 0;
}

static int cprh_dummy_set_performance_state(struct generic_pm_domain *domain,
					    unsigned int state)
{
	return 0;
}

static int cpr_set_performance_state(struct generic_pm_domain *domain,
				     unsigned int state)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;
	struct corner *corner, *end;
	int ret = 0;

	guard(mutex)(&drv->lock);

	dev_dbg(drv->dev, "setting perf state: %u (prev state: %u thread: %u)\n",
		state, cpr_get_cur_perf_state(thread), thread->id);

	/*
	 * Determine new corner we're going to.
	 * Remove one since lowest performance state is 1.
	 */
	corner = thread->corners + state - 1;
	end = &thread->corners[thread->num_corners - 1];
	if (corner > end || corner < thread->corners)
		return -EINVAL;

	cpr_ctl_disable(thread);

	cpr_irq_clr(thread);
	if (thread->corner != corner)
		cpr_corner_restore(thread, corner);

	ret = cpr_commit_state(thread);
	if (ret)
		return ret;

	cpr_ctl_enable(thread);

	dev_dbg(drv->dev, "set perf state %u on thread %u\n", state, thread->id);

	return ret;
}

/**
 * cpr3_adjust_quot - Adjust the closed-loop quotients
 * @ring_osc_factor:  Ring oscillator adjustment factor
 * @volt_closed_loop: Closed-loop voltage adjustment factor
 *
 * Calculates the quotient adjustment factor based on closed-loop
 * quotients and ring oscillator factor.
 *
 * Return: Adjusted quotient
 */
static int cpr3_adjust_quot(int ring_osc_factor, int volt_closed_loop)
{
	s64 temp = (s64)ring_osc_factor * volt_closed_loop;

	return (int)div_s64(temp, 1000000);
}

/**
 * cpr_fuse_corner_init() - Calculate fuse corner table
 * @thread: Structure holding CPR thread-specific parameters
 *
 * This function populates the fuse corners table by reading the
 * values from the fuses, eventually adjusting them with a fixed
 * per-corner offset and doing basic checks about them being
 * supported by the regulator that is assigned to this CPR - if
 * it is available (on CPR-Hardened, there is no usable vreg, as
 * that is protected by the hypervisor).
 *
 * Return: Zero for success, negative number on error
 */
static int cpr_fuse_corner_init(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	const struct cpr_thread_desc *desc = thread->desc;
	const struct cpr_fuse *cpr_fuse = thread->cpr_fuses;
	struct fuse_corner_data *fdata;
	struct fuse_corner *fuse, *prev_fuse, *end;
	int i, ret;

	/* Populate fuse_corner members */
	fuse = thread->fuse_corners;
	prev_fuse = &fuse[0];
	end = &fuse[desc->num_fuse_corners - 1];
	fdata = desc->fuse_corner_data;

	for (i = 0; fuse <= end; fuse++, cpr_fuse++, i++, fdata++) {
		ret = cpr_populate_fuse_common(drv->dev, fdata, cpr_fuse,
					       fuse, drv->vreg_step,
					       desc->init_voltage_width,
					       desc->init_voltage_step);
		if (ret)
			return ret;

		/* CPRh: no regulator access... */
		if (drv->desc->cpr_type == CTRL_TYPE_CPRH)
			goto skip_pvs_restrict;

		/* Re-check if corner voltage range is supported by regulator */
		ret = cpr_check_vreg_constraints(drv->dev, drv->vreg, fuse);
		if (ret)
			return ret;

skip_pvs_restrict:
		if (fuse->uV < prev_fuse->uV)
			fuse->uV = prev_fuse->uV;
		if (fuse->fused_uV < prev_fuse->fused_uV)
			fuse->fused_uV = prev_fuse->fused_uV;
		prev_fuse = fuse;
		dev_dbg(drv->dev, "fuse corner %d: [%d %d %d] RO%u quot %d\n",
			i, fuse->min_uV, fuse->uV, fuse->max_uV,
			fuse->ring_osc_idx, fuse->quot);

		/* Check if constraints are valid */
		if (fuse->uV < fuse->min_uV || fuse->uV > fuse->max_uV) {
			dev_err(drv->dev, "fuse corner %d: Bad voltage range.\n", i);
			return -EINVAL;
		}
	}

	return 0;
}

static void cpr3_restrict_corner(struct corner *corner, int threshold,
				 int hysteresis, int step)
{
	if (threshold > corner->min_uV && threshold <= corner->max_uV) {
		if (corner->uV >= threshold) {
			corner->min_uV = max(corner->min_uV,
					     threshold - hysteresis);
			if (corner->min_uV > corner->uV)
				corner->uV = corner->min_uV;
		} else {
			corner->max_uV = threshold;
			corner->max_uV -= step;
		}
	}
}

/*
 * cprh_corner_adjust_opps() - Set voltage on each CPU OPP table entry
 *
 * On CPR-Hardened, the voltage level is controlled internally through
 * the OSM hardware: in order to initialize the latter, we have to
 * communicate the voltage to its driver, so that it will be able to
 * write the right parameters (as they have to be set both on the CPRh
 * and on the OSM) on it.
 * This function is called only for CPRh.
 *
 * Return: Zero for success, negative number for error.
 */
static int cprh_corner_adjust_opps(struct cpr_thread *thread)
{
	struct corner *corner = thread->corners;
	struct cpr_drv *drv = thread->drv;
	int i, ret;

	for (i = 0; i < thread->num_corners; i++) {
		struct dev_pm_opp *opp;

		/*
		 * The consumer only holds the operating points of its speed
		 * bin, while the corners describe every bin, so a corner
		 * which no operating point requires is unused on this part.
		 */
		opp = dev_pm_opp_find_freq_exact(thread->attached_cpu_dev,
						 corner[i].freq, true);
		if (IS_ERR(opp)) {
			dev_dbg(drv->dev, "corner %d (%llu Hz) is unused\n",
				i, corner[i].freq);
			continue;
		}
		dev_pm_opp_put(opp);

		ret = dev_pm_opp_adjust_voltage(thread->attached_cpu_dev,
						corner[i].freq,
						corner[i].uV,
						corner[i].min_uV,
						corner[i].max_uV);
		if (ret)
			return ret;

		dev_dbg(drv->dev, "OPP voltage adjusted for %llu Hz, %d uV\n",
			corner[i].freq, corner[i].uV);
	}

	return 0;
}

static int cpr3_ro_factor(const struct cpr_thread_desc *tdesc,
			  unsigned int fnum, unsigned int ro)
{
	int sf_idx = tdesc->ro_scaling_factor_common ? 0 : fnum;

	return tdesc->ro_scaling_factor[sf_idx][ro];
}

static int cpr3_interpolate(u64 f_low, int y_low, u64 f_high, int y_high,
			    u64 f)
{
	if (f_low >= f_high || y_low > y_high || f < f_low || f > f_high)
		return y_high;

	return y_high - (int)div64_u64((u64)(y_high - y_low) * (f_high - f),
				       f_high - f_low);
}

/*
 * Each fuse corner above the lowest one spans a quotient range: it ends at
 * the fused quotient and starts at the top of the fuse corner below when both
 * use the same RO, or at the fused quotient minus the fused offset otherwise.
 * The closed-loop adjustment of each end is the one of its own fuse corner.
 */
static int cpr3_fuse_corner_quots(struct cpr_thread *thread,
				  int *quot_low, int *quot_high)
{
	const struct cpr_thread_desc *tdesc = thread->desc;
	struct fuse_corner *fuse = thread->fuse_corners;
	struct cpr_drv *drv = thread->drv;
	int i, ro_fac, ret;
	u32 offset;

	ro_fac = cpr3_ro_factor(tdesc, 0, fuse[0].ring_osc_idx);
	quot_low[0] = fuse[0].quot +
		cpr3_adjust_quot(ro_fac,
				 tdesc->fuse_corner_data[0].volt_cloop_adjust);
	quot_high[0] = quot_low[0];

	for (i = 1; i < tdesc->num_fuse_corners; i++) {
		const char *name = thread->cpr_fuses[i].quotient_offset;

		quot_high[i] = fuse[i].quot;
		if (fuse[i].ring_osc_idx == fuse[i - 1].ring_osc_idx) {
			quot_low[i] = quot_high[i - 1];
		} else {
			if (!name)
				return -EINVAL;

			ret = cpr_read_quot_offset(drv->dev, name,
						   &tdesc->fuse_corner_data[i],
						   &offset);
			if (ret)
				return ret;

			quot_low[i] = quot_high[i] - offset;
		}
		quot_high[i] = max(quot_high[i], quot_low[i]);
	}

	for (i = 1; i < tdesc->num_fuse_corners; i++) {
		ro_fac = cpr3_ro_factor(tdesc, i, fuse[i].ring_osc_idx);
		quot_high[i] += cpr3_adjust_quot(ro_fac,
				tdesc->fuse_corner_data[i].volt_cloop_adjust);

		if (fuse[i].ring_osc_idx == fuse[i - 1].ring_osc_idx)
			quot_low[i] = quot_high[i - 1];
		else
			quot_low[i] += cpr3_adjust_quot(ro_fac,
				tdesc->fuse_corner_data[i - 1].volt_cloop_adjust);

		quot_high[i] = max(quot_high[i], quot_low[i]);
	}

	for (i = 0; i < tdesc->num_fuse_corners; i++) {
		fuse[i].quot = quot_high[i];
		dev_dbg(drv->dev, "fuse corner %d: RO%u quot %d..%d\n", i,
			fuse[i].ring_osc_idx, quot_low[i], quot_high[i]);
	}

	return 0;
}

/**
 * cpr3_corner_init() - Calculate and set-up corners for the CPR HW
 * @thread: Structure holding CPR thread-specific parameters
 *
 * This function calculates all the corner parameters by comparing
 * and interpolating the values read from the various set-points
 * read from the fuses (also called "fuse corners") to generate and
 * program to the CPR a lookup table that describes each voltage
 * step, mapped to a performance level (or corner number).
 *
 * It also programs other essential parameters on the CPR and - if
 * we are dealing with CPR-Hardened, it will also enable the internal
 * interface between the Operating State Manager (OSM) and the CPRh
 * in order to achieve CPU DVFS.
 *
 * Return: Zero for success, negative number on error
 */
static int cpr3_corner_init(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	const struct cpr_desc *desc = drv->desc;
	const struct cpr_thread_desc *tdesc = thread->desc;
	int i, ret, total_corners, extra_corners, level;
	int prev_uV = 0, prev_quot = 0;
	unsigned int fnum, fc;
	const struct fuse_corner_data *fdata;
	struct fuse_corner *fuse, *prev_fuse;
	struct corner *corner, *prev_corner, *end;
	struct corner_data *cdata;
	struct dev_pm_opp *opp;
	u32 ring_osc_mask = CPR3_RO_MASK, min_quotient = U32_MAX;
	u64 freq;

	int *quot_low __free(kfree) = kcalloc(tdesc->num_fuse_corners,
					      sizeof(*quot_low), GFP_KERNEL);
	int *quot_high __free(kfree) = kcalloc(tdesc->num_fuse_corners,
					       sizeof(*quot_high), GFP_KERNEL);

	if (!quot_low || !quot_high)
		return -ENOMEM;

	corner = thread->corners;
	prev_corner = &thread->corners[0];
	end = &corner[thread->num_corners - 1];

	cdata = devm_kcalloc(drv->dev, thread->num_corners + drv->extra_corners,
			     sizeof(struct corner_data), GFP_KERNEL);
	if (!cdata)
		return -ENOMEM;

	for (level = 1; level <= thread->num_corners; level++) {
		opp = dev_pm_opp_find_level_exact(&thread->pd.dev, level);
		if (IS_ERR(opp))
			return -EINVAL;

		fc = cpr_get_fuse_corner(opp, thread->id);
		if (!fc) {
			dev_pm_opp_put(opp);
			return -EINVAL;
		}
		fnum = fc - 1;

		freq = cpr_get_opp_hz_for_req(opp, thread->attached_cpu_dev);
		if (!freq) {
			thread->num_corners = max(level - 1, 0);
			end = &thread->corners[thread->num_corners - 1];
			dev_pm_opp_put(opp);
			break;
		}

		cprh_corner_vadj(thread, level, &cdata[level - 1].oloop_vadj,
				 &cdata[level - 1].cloop_vadj);

		cdata[level - 1].fuse_corner = fnum;
		cdata[level - 1].freq = freq;

		fuse = &thread->fuse_corners[fnum];
		dev_dbg(drv->dev, "freq: %llu level: %u fuse level: %u\n",
			freq, dev_pm_opp_get_level(opp) - 1, fnum);
		if (freq > fuse->max_freq)
			fuse->max_freq = freq;
		dev_pm_opp_put(opp);

		/*
		 * Make sure that the frequencies in the table are in ascending
		 * order, as this is critical for the algorithm to work.
		 */
		if (level > 1 && cdata[level - 2].freq > freq) {
			dev_err(drv->dev, "Frequency table not in ascending order.\n");
			return -EINVAL;
		}
	}

	if (thread->num_corners < 2) {
		dev_err(drv->dev, "need at least 2 OPPs to use CPR\n");
		return -EINVAL;
	}

	ret = cpr3_fuse_corner_quots(thread, quot_low, quot_high);
	if (ret)
		return ret;

	/*
	 * Interpolate the open-loop voltage and the target quotient of each
	 * corner between the fmax corners of its fuse corner and the one
	 * below, then apply the per-corner adjustments and limits.
	 */
	for (i = 0; corner <= end; corner++, i++) {
		int uV, quot, ro_fac, step = drv->vreg_step;

		fnum = cdata[i].fuse_corner;
		fdata = &tdesc->fuse_corner_data[fnum];
		fuse = &thread->fuse_corners[fnum];
		ring_osc_mask &= (u16)(~BIT(fuse->ring_osc_idx));

		corner->fuse_corner = fuse;
		corner->freq = cdata[i].freq;

		if (fnum) {
			prev_fuse = fuse - 1;
			uV = cpr3_interpolate(prev_fuse->max_freq,
					      prev_fuse->fused_uV,
					      fuse->max_freq, fuse->fused_uV,
					      corner->freq);
			quot = cpr3_interpolate(prev_fuse->max_freq,
						quot_low[fnum],
						fuse->max_freq, quot_high[fnum],
						corner->freq);
		} else {
			uV = fuse->fused_uV;
			quot = quot_high[0];
		}

		ro_fac = cpr3_ro_factor(tdesc, fnum, fuse->ring_osc_idx);
		quot += cpr3_adjust_quot(ro_fac, cdata[i].cloop_vadj);
		if (i && prev_corner->fuse_corner->ring_osc_idx ==
			 fuse->ring_osc_idx)
			quot = max(quot, prev_quot);
		if (quot <= 0)
			return -EINVAL;

		corner->quot_adjust = fuse->quot - quot;
		min_quotient = min_t(u32, min_quotient, quot);

		uV += cdata[i].oloop_vadj;
		if (i)
			uV = max(uV, prev_uV);
		prev_uV = uV;
		prev_quot = quot;

		corner->max_uV = fuse->max_uV;
		corner->min_uV = fuse->min_uV;
		corner->uV = clamp(roundup(uV, step), corner->min_uV,
				   corner->max_uV);

		/*
		 * Adjust per-corner floor and ceiling voltages so that
		 * they do not overlap the memory Array Power Mux (APM)
		 * nor the Memory Accelerator (MEM-ACC) threshold voltages.
		 */
		if (desc->apm_threshold)
			cpr3_restrict_corner(corner, desc->apm_threshold,
					     desc->apm_hysteresis,
					     drv->vreg_step);
		if (desc->mem_acc_threshold)
			cpr3_restrict_corner(corner, desc->mem_acc_threshold,
					     0, drv->vreg_step);

		/* Reduce the ceiling voltage if needed */
		if (desc->reduce_to_corner_uV)
			corner->max_uV = corner->uV;
		else if (desc->reduce_to_fuse_uV && fuse->uV < corner->max_uV)
			corner->max_uV = max(corner->min_uV, fuse->uV);

		corner->min_uV = max(corner->min_uV,
				     roundup(corner->max_uV - fdata->range_uV,
					     step));
		if (i)
			corner->min_uV = max(corner->min_uV,
					     prev_corner->min_uV);
		corner->uV = max(corner->uV, corner->min_uV);
		corner->max_uV = max(corner->max_uV, corner->min_uV);
		corner->last_uV = corner->uV;

		prev_corner = corner;
		dev_dbg(drv->dev, "corner %d: [%d %d %d] RO%u quot %d\n", i,
			corner->min_uV, corner->uV, corner->max_uV,
			fuse->ring_osc_idx, quot);
	}

	/*
	 * Partially binned parts are only qualified at the highest corner:
	 * every corner keeps its frequency but runs with its parameters.
	 */
	if (drv->force_highest_corner) {
		struct corner *top = &thread->corners[thread->num_corners - 1];

		for (corner = thread->corners; corner < top; corner++) {
			u64 freq = corner->freq;

			*corner = *top;
			corner->freq = freq;
		}
	}

	/* Additional setup for CPRh only */
	if (desc->cpr_type != CTRL_TYPE_CPRH)
		return 0;

	/* If the OPPs can't be adjusted, programming the CPRh is useless */
	ret = cprh_corner_adjust_opps(thread);
	if (ret) {
		dev_err(drv->dev, "Cannot adjust CPU OPP voltages: %d\n", ret);
		return ret;
	}

	total_corners = thread->num_corners;
	extra_corners = drv->extra_corners;

	/* If the APM extra corner exists, add it now. */
	if (desc->apm_crossover && desc->apm_threshold && extra_corners) {
		/* Program the APM crossover corner on the CPR-Hardened */
		thread->corners[total_corners].uV = desc->apm_crossover;
		thread->corners[total_corners].min_uV = desc->apm_crossover;
		thread->corners[total_corners].max_uV = desc->apm_crossover;
		thread->corners[total_corners].is_open_loop = true;

		/*
		 * We have calculated the APM parameters for this clock plan:
		 * make the APM *threshold* available to external callers.
		 * The crossover is used only internally in the CPR.
		 */
		thread->ext_data.apm_threshold_uV = desc->apm_threshold;

		dev_dbg(drv->dev, "corner %d (APM): [%d %d %d] Open-Loop\n",
			total_corners, desc->apm_crossover,
			desc->apm_crossover, desc->apm_crossover);

		total_corners++;
		extra_corners--;
	}

	if (desc->mem_acc_threshold && extra_corners) {
		/* Program the Memory Accelerator threshold corner to CPRh */
		thread->corners[total_corners].uV = desc->mem_acc_threshold;
		thread->corners[total_corners].min_uV = desc->mem_acc_threshold;
		thread->corners[total_corners].max_uV = desc->mem_acc_threshold;
		thread->corners[total_corners].is_open_loop = true;

		/*
		 * We have calculated a mem-acc threshold for this clock plan:
		 * make it available to external callers.
		 */
		thread->ext_data.mem_acc_threshold_uV = desc->mem_acc_threshold;

		dev_dbg(drv->dev, "corner %d (MEMACC): [%d %d %d] Open-Loop\n",
			total_corners, desc->mem_acc_threshold,
			desc->mem_acc_threshold, desc->mem_acc_threshold);

		total_corners++;
		extra_corners--;
	}

	/*
	 * If there are any extra corners left, it means that even though we
	 * expect to fill in both APM and MEM-ACC crossovers, one couldn't
	 * satisfy requirements, which means that the specified parameters
	 * are wrong: in this case, inform the user and bail out, otherwise
	 * if we go on writing the (invalid) table to the CPR-Hardened, the
	 * hardware (in this case, the CPU) will surely freeze and crash.
	 */
	if (unlikely(extra_corners)) {
		dev_err(drv->dev, "APM/MEM-ACC corners: bad parameters.\n");
		return -EINVAL;
	}
	/* Reassign extra_corners, as we have to exclude delta_quot for them */
	extra_corners = drv->extra_corners;

	/* Disable the interface between OSM and CPRh */
	cpr_masked_write(thread, drv->reg_ctl,
			 CPRH_CTL_OSM_ENABLED, 0);

	/* Program the GCNT before unmasking ring oscillator(s) */
	for (i = 0; i < CPR3_RO_COUNT; i++) {
		if (!(ring_osc_mask & BIT(i))) {
			cpr_write(thread, CPR3_REG_GCNT(i), drv->gcnt);
			dev_vdbg(drv->dev, "RO%d gcnt=%d\n", i, drv->gcnt);
		}
	}

	/*
	 * Unmask the ring oscillator(s) that we're going to use: it seems
	 * to be mandatory to do this *before* sending the rest of the
	 * CPRhardened specific configuration.
	 */
	dev_dbg(drv->dev, "Unmasking ring oscillators with mask 0x%x\n", ring_osc_mask);
	cpr_write(thread, CPR3_REG_RO_MASK(tdesc->hw_tid), ring_osc_mask);

	/* Setup minimum quotients for ring oscillators */
	for (i = 0; i < CPR3_RO_COUNT; i++) {
		u32 tgt_quot_reg = CPR3_REG_TARGET_QUOT(tdesc->hw_tid, i);
		u32 tgt_quot_val = 0;

		if (!(ring_osc_mask & BIT(i)))
			tgt_quot_val = min_quotient;

		cpr_write(thread, tgt_quot_reg, tgt_quot_val);
		dev_vdbg(drv->dev, "Programmed min quotient %u for Ring Oscillator %d\n",
			 tgt_quot_val, tgt_quot_reg);
	}

	for (i = 0; i < total_corners; i++) {
		int volt_oloop_steps, volt_floor_steps, delta_quot_steps;
		int ring_osc;
		u32 val;

		val = thread->corners[i].uV - desc->cpr_base_voltage;
		volt_oloop_steps = DIV_ROUND_UP(val, drv->vreg_step);

		val = thread->corners[i].min_uV - desc->cpr_base_voltage;
		volt_floor_steps = DIV_ROUND_UP(val, drv->vreg_step);

		/*
		 * If we are accessing corners that are not used as
		 * an active DCVS set-point, then always select RO 0
		 * and zero out the delta quotient.
		 */
		if (i >= thread->num_corners) {
			ring_osc = 0;
			delta_quot_steps = 0;
		} else {
			fuse = thread->corners[i].fuse_corner;
			ring_osc = fuse->ring_osc_idx;
			val = fuse->quot - thread->corners[i].quot_adjust;
			val -= min_quotient;
			delta_quot_steps = DIV_ROUND_UP(val,
						CPRH_DELTA_QUOT_STEP_FACTOR);
		}

		if (volt_oloop_steps > CPRH_CORNER_INIT_VOLTAGE_MAX_VALUE  ||
		    volt_floor_steps > CPRH_CORNER_FLOOR_VOLTAGE_MAX_VALUE ||
		    delta_quot_steps > CPRH_CORNER_QUOT_DELTA_MAX_VALUE) {
			dev_err(drv->dev, "Invalid cfg: oloop=%d, floor=%d, delta=%d\n",
				volt_oloop_steps, volt_floor_steps,
				delta_quot_steps);
			return -EINVAL;
		}
		/* Green light: Go, Go, Go! */

		/* Set number of open-loop steps */
		val = FIELD_PREP(CPRH_CORNER_INIT_VOLTAGE_MASK, volt_oloop_steps);

		/* Set number of floor voltage steps */
		val |= FIELD_PREP(CPRH_CORNER_FLOOR_VOLTAGE_MASK, volt_floor_steps);

		/* Set number of target quotient delta steps */
		val |= FIELD_PREP(CPRH_CORNER_QUOT_DELTA_MASK, delta_quot_steps);

		/* Select ring oscillator for this corner */
		val |= FIELD_PREP(CPRH_CORNER_RO_SEL_MASK, ring_osc);

		/* Open loop corner is usually APM/ACC crossover */
		if (thread->corners[i].is_open_loop) {
			dev_dbg(drv->dev, "Disabling Closed-Loop on corner %d\n", i);
			val |= CPRH_CORNER_CPR_CL_DISABLE;
		}
		cpr_write(thread, CPRH_REG_CORNER(drv, tdesc->hw_tid, i), val);

		dev_dbg(drv->dev, "steps [%d]: open-loop %d, floor %d, delta_quot %d\n",
			i, volt_oloop_steps, volt_floor_steps,
			delta_quot_steps);
	}

	/* YAY! Setup is done! Enable the internal loop to start CPR. */
	cpr_masked_write(thread, CPR3_REG_CPR_CTL,
			 CPR3_CPR_CTL_LOOP_EN_MASK,
			 CPR3_CPR_CTL_LOOP_EN_MASK);

	/*
	 * All the writes are going through before enabling internal
	 * communication between the OSM and the CPRh controllers
	 * because we are never using relaxed accessors, but should
	 * we use them, it would be critical to issue a barrier here,
	 * otherwise there is a high risk of hardware lockups due to
	 * under-voltage for the selected CPU clock.
	 *
	 * Please note that the CPR-hardened gets set-up in Linux but
	 * then gets actually used in firmware (and only by the OSM);
	 * after handing it off we will have no more control on it.
	 */

	/* Enable the interface between OSM and CPRh */
	cpr_masked_write(thread, drv->reg_ctl,
			 CPRH_CTL_OSM_ENABLED,
			 CPRH_CTL_OSM_ENABLED);

	/* On success, free cdata manually */
	devm_kfree(drv->dev, cdata);

	return 0;
}

/**
 * cpr3_init_parameters() - Initialize CPR global parameters
 * @drv: Main driver structure
 *
 * Initial "integrity" checks and setup for the thread-independent parameters.
 *
 * Return: Zero for success, negative number on error
 */
static int cpr3_init_parameters(struct cpr_drv *drv)
{
	const struct cpr_desc *desc = drv->desc;
	struct clk *clk;

	/* On CPRh this clock is not always-on... */
	if (desc->cpr_type == CTRL_TYPE_CPRH)
		clk = devm_clk_get_enabled(drv->dev, NULL);
	else
		clk = devm_clk_get(drv->dev, NULL);
	if (IS_ERR(clk)) {
		dev_err(drv->dev, "Couldn't get the reference clock: %ld\n", PTR_ERR(clk));
		return PTR_ERR(clk);
	}

	drv->ref_clk_khz = clk_get_rate(clk);
	do_div(drv->ref_clk_khz, 1000);

	if (desc->cpr_type != CTRL_TYPE_CPRH)
		devm_clk_put(drv->dev, clk);

	/*
	 * Read the CPR version register only from CPR3 onwards:
	 * this is needed to get the additional register offsets.
	 *
	 * Note: When threaded, even if multi-controller, there
	 *       is no chance to have different versions at the
	 *       same time in the same domain, so it is safe to
	 *       check this only on the first controller/thread.
	 */
	drv->cpr_hw_rev = cpr_read(&drv->threads[0], CPR3_REG_CPR_VERSION);
	dev_dbg(drv->dev, "CPR hardware revision: 0x%x\n", drv->cpr_hw_rev);

	if (drv->cpr_hw_rev >= CPRH_CPR_VERSION_4P5) {
		drv->reg_corner = 0x3500;
		drv->reg_corner_tid = 0xa0;
		drv->reg_ctl = 0x3a80;
		drv->reg_status = 0x3a84;
	} else {
		drv->reg_corner = 0x3a00;
		drv->reg_corner_tid = 0;
		drv->reg_ctl = 0x3aa0;
		drv->reg_status = 0x3aa4;
	}

	dev_dbg(drv->dev, "up threshold = %u, down threshold = %u\n",
		desc->up_threshold, desc->down_threshold);

	return 0;
}

/**
 * cpr3_find_initial_corner() - Finds boot-up p-state and enables CPR
 * @thread: Structure holding CPR thread-specific parameters
 *
 * Differently from CPRv1, from CPRv3 onwards when we successfully find
 * the target boot-up performance state, we must refresh the HW
 * immediately to guarantee system stability and to avoid overheating
 * during the boot process, thing that would more likely happen without
 * this driver doing its job.
 *
 * Return: Zero for success, negative number on error
 */
static int cpr3_find_initial_corner(struct cpr_thread *thread)
{
	struct cpr_drv *drv = thread->drv;
	struct corner *corner;
	int uV, idx;

	idx = cpr_find_initial_corner(drv->dev, thread->cpu_clk,
				      thread->corners,
				      thread->num_corners);
	if (idx < 0)
		return idx;

	cpr_ctl_disable(thread);

	corner = &thread->corners[idx];
	cpr_corner_restore(thread, corner);

	uV = regulator_get_voltage(drv->vreg);
	uV = clamp(uV, corner->min_uV, corner->max_uV);

	corner->last_uV = uV;
	if (!drv->last_uV)
		drv->last_uV = uV;

	cpr_commit_state(thread);
	thread->enabled = true;
	cpr_switch(drv);

	return 0;
}

static const int msm8998_gold_scaling_factor[][CPR3_RO_COUNT] = {
	[0] = {
		2857, 3057, 2828, 2952, 2699, 2798, 2446, 2631,
		2629, 2578, 2244, 3344, 3289, 3137, 3164, 2655
	},
	[1] = {
		2857, 3057, 2828, 2952, 2699, 2798, 2446, 2631,
		2629, 2578, 2244, 3344, 3289, 3137, 3164, 2655
	},
	[2] = {
		2603, 2755, 2676, 2777, 2573, 2685, 2465, 2610,
		2312, 2423, 2243, 3104, 3022, 3036, 2740, 2303
	},
	[3] = {
		1901, 2016, 2096, 2228, 2034, 2161, 2077, 2188,
		1565, 1870, 1925, 2235, 2205, 2413, 1762, 1478
	}
};

static const int msm8998_silver_scaling_factor[][CPR3_RO_COUNT] = {
	[0] = {
		2595, 2794, 2577, 2762, 2471, 2674, 2199, 2553,
		3189, 3255, 3192, 2962, 3054, 2982, 2042, 2945
	},
	[1] = {
		2595, 2794, 2577, 2762, 2471, 2674, 2199, 2553,
		3189, 3255, 3192, 2962, 3054, 2982, 2042, 2945
	},
	[2] = {
		2391, 2550, 2483, 2638, 2382, 2564, 2259, 2555,
		2766, 3041, 2988, 2935, 2873, 2688, 2013, 2784
	},
	[3] = {
		2066, 2153, 2300, 2434, 2220, 2386, 2288, 2465,
		2028, 2511, 2487, 2734, 2554, 2117, 1892, 2377
	}
};

static const int msm8998_gold_oloop_vadj[] = {
	0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, -8000, -12000, -12000, -12000, -12000,
	-12000, -12000, -16000, -16000, -20000, -16000, -16000, -16000,
	-12000, -28000, -28000, -28000, -28000, -28000, -28000, -28000,
};

static const int msm8998_gold_cloop_vadj[] = {
	0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, -10000, -10000, -11000, -12000, -12000,
	-13000, -14000, -14000, -15000, -16000, -16000, -17000, -15000,
	-13000, -26000, -26000, -27000, -27000, -28000, -28000, -28000,
};

static const struct cprh_vadj msm8998_gold_bin_vadj[] = {
	{ .bins = BIT(1), .level = 24, .oloop = -16000, .cloop = -16000 },
	{ .bins = BIT(1), .level = 25, .oloop = -16000, .cloop = -15000 },
	{ .bins = BIT(2) | BIT(3), .level = 25, .oloop = -12000, .cloop = -14000 },
	{ .bins = BIT(1), .level = 26, .oloop = -28000, .cloop = -28000 },
	{ .bins = BIT(2), .level = 26, .oloop = -28000, .cloop = -27000 },
	{ .bins = BIT(2) | BIT(3), .level = 27, .oloop = -28000, .cloop = -27000 },
	{ .bins = BIT(2), .level = 28, .oloop = -28000, .cloop = -28000 },
	{ .bins = BIT(2) | BIT(3), .level = 29, .oloop = -28000, .cloop = -28000 },
};

static const int msm8998_silver_oloop_vadj[] = {
	0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, -12000, -12000, -12000, -12000, -12000,
	-16000, -16000, -20000, -24000, -28000, -28000,
};

static const int msm8998_silver_cloop_vadj[] = {
	0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, -10000, -11000, -12000, -13000, -14000,
	-14000, -15000, -21000, -24000, -26000, -28000,
};

static const struct cpr_thread_desc msm8998_thread_gold = {
	.controller_id = 1,
	.oloop_vadj = msm8998_gold_oloop_vadj,
	.cloop_vadj = msm8998_gold_cloop_vadj,
	.num_vadj = ARRAY_SIZE(msm8998_gold_oloop_vadj),
	.bin_vadj = msm8998_gold_bin_vadj,
	.num_bin_vadj = ARRAY_SIZE(msm8998_gold_bin_vadj),
	.hw_tid = 0,
	.ro_scaling_factor = msm8998_gold_scaling_factor,
	.sensor_range_start = 0,
	.sensor_range_end = 9,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 9,
	.step_quot_init_max = 14,
	.num_fuse_corners = 4,
	.fuse_corner_data = (struct fuse_corner_data[]){
		[0] = {
			.ref_uV = 756000,
			.max_uV = 828000,
			.min_uV = 568000,
			.range_uV = 32000,
			.volt_cloop_adjust = 0,
			.volt_oloop_adjust = 8000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[1] = {
			.ref_uV = 756000,
			.max_uV = 828000,
			.min_uV = 568000,
			.range_uV = 32000,
			.volt_cloop_adjust = 0,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
			.quot_offset_lsb_bits = 3,
		},
		[2] = {
			.ref_uV = 828000,
			.max_uV = 900000,
			.min_uV = 632000,
			.range_uV = 32000,
			.volt_cloop_adjust = 12000,
			.volt_oloop_adjust = 12000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[3] = {
			.ref_uV = 1056000,
			.max_uV = 1136000,
			.min_uV = 772000,
			.range_uV = 40000,
			.volt_cloop_adjust = 50000,
			.volt_oloop_adjust = 52000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_thread_desc msm8998_thread_silver = {
	.controller_id = 0,
	.oloop_vadj = msm8998_silver_oloop_vadj,
	.cloop_vadj = msm8998_silver_cloop_vadj,
	.num_vadj = ARRAY_SIZE(msm8998_silver_oloop_vadj),
	.hw_tid = 0,
	.ro_scaling_factor = msm8998_silver_scaling_factor,
	.sensor_range_start = 0,
	.sensor_range_end = 6,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 11,
	.step_quot_init_max = 12,
	.num_fuse_corners = 4,
	.fuse_corner_data = (struct fuse_corner_data[]){
		[0] = {
			.ref_uV = 688000,
			.max_uV = 828000,
			.min_uV = 568000,
			.range_uV = 32000,
			.volt_cloop_adjust = 20000,
			.volt_oloop_adjust = 40000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[1] = {
			.ref_uV = 756000,
			.max_uV = 828000,
			.min_uV = 568000,
			.range_uV = 32000,
			.volt_cloop_adjust = 26000,
			.volt_oloop_adjust = 24000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[2] = {
			.ref_uV = 828000,
			.max_uV = 900000,
			.min_uV = 632000,
			.range_uV = 32000,
			.volt_cloop_adjust = 12000,
			.volt_oloop_adjust = 12000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,

		},
		[3] = {
			.ref_uV = 1056000,
			.max_uV = 1056000,
			.min_uV = 772000,
			.range_uV = 40000,
			.volt_cloop_adjust = 30000,
			.volt_oloop_adjust = 30000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_desc msm8998_cpr_desc = {
	.cpr_type = CTRL_TYPE_CPRH,
	.num_threads = 2,
	.mem_acc_threshold = 852000,
	.apm_threshold = 800000,
	.apm_crossover = 880000,
	.apm_hysteresis = 0,
	.cpr_base_voltage = 352000,
	.cpr_max_voltage = 1200000,
	.timer_delay_us = 5000,
	.timer_cons_up = 0,
	.timer_cons_down = 2,
	.up_threshold = 2,
	.down_threshold = 2,
	.idle_clocks = 15,
	.count_mode = CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_MIN,
	.count_repeat = 1,
	.gcnt_us = 1,
	.vreg_step_fixed = 4000,
	.vreg_step_up_limit = 1,
	.vreg_step_down_limit = 1,
	.vdd_settle_time_us = 33,
	.corner_settle_time_us = 5,
	.reduce_to_corner_uV = true,
	.hw_closed_loop_en = true,
	.threads = (const struct cpr_thread_desc *[]) {
		&msm8998_thread_silver,
		&msm8998_thread_gold,
	},
};

static const struct cpr_acc_desc msm8998_cpr_acc_desc = {
	.cpr_desc = &msm8998_cpr_desc,
};

static const int sdm630_gold_scaling_factor[][CPR3_RO_COUNT] = {
	/* Same RO factors for all fuse corners */
	{
		4040, 4230,    0, 2210, 2560, 2450, 2230, 2220,
		2410, 2300, 2560, 2470, 1600, 3120, 2620, 2280
	}
};

static const int sdm630_silver_scaling_factor[][CPR3_RO_COUNT] = {
	/* Same RO factors for all fuse corners */
	{
		3600, 3600, 3830, 2430, 2520, 2700, 1790, 1760,
		1970, 1880, 2110, 2010, 2510, 4900, 4370, 4780,
	}
};

static const struct cpr_thread_desc sdm630_thread_gold = {
	.controller_id = 0,
	.hw_tid = 0,
	.ro_scaling_factor = sdm630_gold_scaling_factor,
	.ro_scaling_factor_common = true,
	.sensor_range_start = 0,
	.sensor_range_end = 6,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 12,
	.step_quot_init_max = 14,
	.num_fuse_corners = 5,
	.fuse_corner_data = (struct fuse_corner_data[]){
		[0] = {
			.ref_uV = 644000,
			.max_uV = 724000,
			.min_uV = 588000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 15000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[1] = {
			.ref_uV = 788000,
			.max_uV = 788000,
			.min_uV = 652000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 5000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[2] = {
			.ref_uV = 868000,
			.max_uV = 868000,
			.min_uV = 712000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 5000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[3] = {
			.ref_uV = 988000,
			.max_uV = 988000,
			.min_uV = 784000,
			.range_uV = 66000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[4] = {
			.ref_uV = 1068000,
			.max_uV = 1068000,
			.min_uV = 844000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_thread_desc sdm630_thread_silver = {
	.controller_id = 1,
	.hw_tid = 0,
	.ro_scaling_factor = sdm630_silver_scaling_factor,
	.ro_scaling_factor_common = true,
	.sensor_range_start = 0,
	.sensor_range_end = 6,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 12,
	.step_quot_init_max = 14,
	.num_fuse_corners = 3,
	.fuse_corner_data = (struct fuse_corner_data[]){
		[0] = {
			.ref_uV = 644000,
			.max_uV = 724000,
			.min_uV = 588000,
			.range_uV = 32000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[1] = {
			.ref_uV = 788000,
			.max_uV = 788000,
			.min_uV = 652000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		[2] = {
			.ref_uV = 1068000,
			.max_uV = 1068000,
			.min_uV = 844000,
			.range_uV = 40000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 0,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_desc sdm630_cpr_desc = {
	.cpr_type = CTRL_TYPE_CPRH,
	.num_threads = 2,
	.apm_threshold = 872000,
	.apm_crossover = 872000,
	.apm_hysteresis = 20000,
	.cpr_base_voltage = 400000,
	.cpr_max_voltage = 1300000,
	.timer_delay_us = 5000,
	.timer_cons_up = 0,
	.timer_cons_down = 2,
	.up_threshold = 2,
	.down_threshold = 2,
	.idle_clocks = 15,
	.count_mode = CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_MIN,
	.count_repeat = 14,
	.gcnt_us = 1,
	.vreg_step_fixed = 4000,
	.vreg_step_up_limit = 1,
	.vreg_step_down_limit = 1,
	.vdd_settle_time_us = 33,
	.corner_settle_time_us = 5,
	.reduce_to_corner_uV = true,
	.hw_closed_loop_en = true,
	.reset_step_quot_loop_en = true,
	.threads = (const struct cpr_thread_desc *[]) {
		&sdm630_thread_gold,
		&sdm630_thread_silver,
	},
};

static const struct cpr_acc_desc sdm630_cpr_acc_desc = {
	.cpr_desc = &sdm630_cpr_desc,
};

static const struct cpr_thread_desc sdm660_thread_gold = {
	.controller_id = 0,
	.hw_tid = 0,
	.ro_scaling_factor = sdm630_gold_scaling_factor,
	.ro_scaling_factor_common = true,
	.sensor_range_start = 0,
	.sensor_range_end = 9,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 12,
	.step_quot_init_max = 14,
	.num_fuse_corners = 5,
	.fuse_corner_data = (struct fuse_corner_data[]){
		{
			.ref_uV = 724000,
			.max_uV = 724000,
			.min_uV = 596000,
			.range_uV = 40000,
			.volt_cloop_adjust = -22000,
			.volt_oloop_adjust = 16000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 788000,
			.max_uV = 788000,
			.min_uV = 652000,
			.range_uV = 40000,
			.volt_cloop_adjust = -9000,
			.volt_oloop_adjust = 27000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 868000,
			.max_uV = 868000,
			.min_uV = 712000,
			.range_uV = 40000,
			.volt_cloop_adjust = -7000,
			.volt_oloop_adjust = 39000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 988000,
			.max_uV = 988000,
			.min_uV = 784000,
			.range_uV = 66000,
			.volt_cloop_adjust = -2000,
			.volt_oloop_adjust = 39000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 1068000,
			.max_uV = 1068000,
			.min_uV = 844000,
			.range_uV = 40000,
			.volt_cloop_adjust = 11000,
			.volt_oloop_adjust = 20000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_thread_desc sdm660_thread_silver = {
	.controller_id = 1,
	.hw_tid = 0,
	.ro_scaling_factor = sdm630_silver_scaling_factor,
	.ro_scaling_factor_common = true,
	.sensor_range_start = 0,
	.sensor_range_end = 6,
	.init_voltage_step = 10000,
	.init_voltage_width = 6,
	.step_quot_init_min = 12,
	.step_quot_init_max = 14,
	.num_fuse_corners = 5,
	.fuse_corner_data = (struct fuse_corner_data[]){
		{
			.ref_uV = 644000,
			.max_uV = 724000,
			.min_uV = 588000,
			.range_uV = 32000,
			.volt_cloop_adjust = -32000,
			.volt_oloop_adjust = -4000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 724000,
			.max_uV = 724000,
			.min_uV = 596000,
			.range_uV = 32000,
			.volt_cloop_adjust = -30000,
			.volt_oloop_adjust = 4000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 788000,
			.max_uV = 788000,
			.min_uV = 652000,
			.range_uV = 40000,
			.volt_cloop_adjust = -29000,
			.volt_oloop_adjust = 7000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 868000,
			.max_uV = 868000,
			.min_uV = 712000,
			.range_uV = 44000,
			.volt_cloop_adjust = -23000,
			.volt_oloop_adjust = 19000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
		{
			.ref_uV = 1068000,
			.max_uV = 1068000,
			.min_uV = 844000,
			.range_uV = 40000,
			.volt_cloop_adjust = -21000,
			.volt_oloop_adjust = -8000,
			.quot_offset = 0,
			.quot_scale = 1,
			.quot_adjust = 0,
			.quot_offset_scale = 5,
			.quot_offset_adjust = 0,
		},
	},
};

static const struct cpr_desc sdm660_cpr_desc = {
	.cpr_type = CTRL_TYPE_CPRH,
	.num_threads = 2,
	.apm_threshold = 872000,
	.apm_crossover = 872000,
	.apm_hysteresis = 20000,
	.cpr_base_voltage = 400000,
	.cpr_max_voltage = 1300000,
	.timer_delay_us = 5000,
	.timer_cons_up = 0,
	.timer_cons_down = 2,
	.up_threshold = 2,
	.down_threshold = 2,
	.idle_clocks = 15,
	.count_mode = CPR3_CPR_CTL_COUNT_MODE_ALL_AT_ONCE_MIN,
	.count_repeat = 14,
	.gcnt_us = 1,
	.vreg_step_fixed = 4000,
	.vreg_step_up_limit = 1,
	.vreg_step_down_limit = 1,
	.vdd_settle_time_us = 33,
	.corner_settle_time_us = 5,
	.reduce_to_corner_uV = true,
	.hw_closed_loop_en = true,
	.reset_step_quot_loop_en = true,
	.threads = (const struct cpr_thread_desc *[]) {
		&sdm660_thread_gold,
		&sdm660_thread_silver,
	},
};

static const struct cpr_acc_desc sdm660_cpr_acc_desc = {
	.cpr_desc = &sdm660_cpr_desc,
};

static int cpr_power_off(struct generic_pm_domain *domain)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);

	return cpr_disable(thread);
}

static int cpr_power_on(struct generic_pm_domain *domain)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);

	return cpr_enable(thread);
}

static void cpr_pd_detach_dev(struct generic_pm_domain *domain,
			      struct device *dev)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;

	guard(mutex)(&drv->lock);

	dev_dbg(drv->dev, "detach callback for: %s\n", dev_name(dev));
	thread->attached_cpu_dev = NULL;
	thread->pd_dev = NULL;
}

/**
 * cpr_init_corners() - Initialise the corners of an attached CPRh thread
 * @pd_dev:  Device the power domain was attached to
 * @cpu_dev: Device owning the operating points to adjust
 *
 * The corner voltages are computed from the fuses and written into the
 * operating points of @cpu_dev, so this can only run once that table has
 * been populated.
 *
 * Returns: Zero for success, otherwise negative value on errors.
 */
static int cpr_init_corners(struct device *pd_dev, struct device *cpu_dev)
{
	struct cpr_ext_data *ext_data = dev_get_drvdata(pd_dev);
	struct cpr_thread *thread;
	struct cpr_drv *drv;
	int ret;

	if (!ext_data)
		return -ENODEV;

	thread = container_of(ext_data, struct cpr_thread, ext_data);
	drv = thread->drv;

	guard(mutex)(&drv->lock);

	if (thread->attached_cpu_dev)
		return 0;

	thread->attached_cpu_dev = cpu_dev;

	ret = cpr3_corner_init(thread);
	if (ret) {
		thread->attached_cpu_dev = NULL;
		return dev_err_probe(drv->dev, ret,
				     "Couldn't initialize corners\n");
	}

	dev_info(drv->dev, "thread %d initialized with %u OPPs\n",
		 thread->id, thread->num_corners);

	return 0;
}

static int cpr_pd_attach_dev(struct generic_pm_domain *domain,
			     struct device *dev)
{
	struct cpr_thread *thread = container_of(domain, struct cpr_thread, pd);
	struct cpr_drv *drv = thread->drv;
	const struct acc_desc *acc_desc = drv->acc_desc;
	int ret = 0;

	guard(mutex)(&drv->lock);

	dev_dbg(drv->dev, "attach callback for: %s\n", dev_name(dev));

	/*
	 * The consumer looks the exported data up on every device it attaches,
	 * so publish it each time.
	 */
	dev_set_drvdata(dev, &thread->ext_data);

	/*
	 * This driver only supports scaling voltage for a CPU cluster
	 * where all CPUs in the cluster share a single regulator.
	 * Therefore, initialize only once, for the first CPU device that
	 * gets attached. This is not an error condition.
	 */
	if (thread->pd_dev)
		return 0;

	/*
	 * cpr_scale_voltage() requires the direction (if we are changing
	 * to a higher or lower OPP). The first time
	 * cpr_set_performance_state() is called, there is no previous
	 * performance state defined. Therefore, we call
	 * cpr_find_initial_corner() that gets the CPU clock frequency
	 * set by the bootloader, so that we can determine the direction
	 * the first time cpr_set_performance_state() is called.
	 */
	thread->cpu_clk = devm_clk_get(dev, NULL);
	if (drv->desc->cpr_type != CTRL_TYPE_CPRH && IS_ERR(thread->cpu_clk)) {
		ret = PTR_ERR(thread->cpu_clk);
		if (ret != -EPROBE_DEFER)
			dev_err(drv->dev, "could not get cpu clk: %d\n", ret);
		return ret;
	}
	thread->pd_dev = dev;
	if (drv->desc->cpr_type != CTRL_TYPE_CPRH)
		thread->attached_cpu_dev = dev;

	/*
	 * We are exporting the APM and MEM-ACC thresholds to the caller;
	 * while APM is necessary in the CPU CPR case, MEM-ACC may not be,
	 * depending on the SoC and on fuses.
	 * Initialize both to an invalid value, so that the caller can check
	 * if they got calculated or read from fuses in this driver.
	 */
	thread->ext_data.apm_threshold_uV = -1;
	thread->ext_data.mem_acc_threshold_uV = -1;
	thread->ext_data.init_corners = cpr_init_corners;

	dev_dbg(drv->dev, "attached to: %s\n", dev_name(dev));

	/*
	 * Everything related to (virtual) corners has to be initialized
	 * here, when attaching to the power domain, since we need to know
	 * the maximum frequency for each fuse corner, and this is only
	 * available after the cpufreq driver has attached to us.
	 * The reason for this is that we need to know the highest
	 * frequency associated with each fuse corner.
	 */
	ret = dev_pm_opp_get_opp_count(&thread->pd.dev);
	if (ret < 0) {
		dev_err(drv->dev, "could not get OPP count\n");
		thread->pd_dev = NULL;
		return ret;
	}
	thread->num_corners = ret;

	thread->corners = devm_kcalloc(drv->dev,
				       thread->num_corners +
				       drv->extra_corners,
				       sizeof(*thread->corners),
				       GFP_KERNEL);
	if (!thread->corners)
		return -ENOMEM;

	/*
	 * On CPR-Hardened the corners are initialized from the operating
	 * points of the consumer, which cannot be populated before the power
	 * domain has been attached. The consumer calls back into
	 * cpr_init_corners() once it has added them.
	 */
	if (drv->desc->cpr_type == CTRL_TYPE_CPRH)
		return 0;

	ret = cpr3_corner_init(thread);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't initialize corners\n");

	if (drv->desc->cpr_type != CTRL_TYPE_CPRH) {
		ret = cpr3_find_initial_corner(thread);
		if (ret)
			return dev_err_probe(dev, ret, "Couldn't find initial corner\n");

		if (acc_desc && acc_desc->config)
			regmap_multi_reg_write(drv->tcsr, acc_desc->config,
					       acc_desc->num_regs_per_fuse);

		/* Enable ACC if required */
		if (acc_desc && acc_desc->enable_mask)
			regmap_set_bits(drv->tcsr, acc_desc->enable_reg,
					acc_desc->enable_mask);
	}
	dev_info(drv->dev, "thread %d initialized with %u OPPs\n",
		 thread->id, thread->num_corners);

	return ret;
}

static int cpr3_debug_info_show(struct seq_file *s, void *unused)
{
	struct cpr_thread *thread = s->private;
	struct fuse_corner *fuse = thread->fuse_corners;
	struct corner *corner = thread->corners;
	u32 tid = thread->desc->hw_tid;
	u32 ctl, irq_status, reg;
	unsigned int i;

	if (thread->drv->desc->cpr_type != CTRL_TYPE_CPRH) {
		seq_printf(s, "current_volt = %d uV\n", thread->drv->last_uV);
		seq_printf(s, "requested voltage: %d uV\n", thread->corner->last_uV);
	}

	irq_status = cpr_read(thread, CPR3_REG_IRQ_STATUS);
	seq_printf(s, "irq_status = 0x%x\n", irq_status);

	ctl = cpr_read(thread, CPR3_REG_CPR_CTL);
	seq_printf(s, "cpr_ctl = 0x%x\n", ctl);

	seq_printf(s, "thread %d - hw tid: %u - enabled: %d:\n",
		   thread->id, thread->desc->hw_tid, thread->enabled);
	seq_printf(s, "%d corners, derived from %d fuse corners\n",
		   thread->num_corners, thread->desc->num_fuse_corners);


	/* The corners have not been initialized yet. */
	if (!thread->num_corners)
		return 0;

	for (i = 0; i < thread->num_corners; i++, corner++)
		seq_printf(s, "corner %d - uV=[%d %d %d] quot=%d freq=%llu\n",
			   i, corner->min_uV, corner->uV, corner->max_uV,
			   corner->fuse_corner->quot - corner->quot_adjust,
			   corner->freq);

	for (i = 0; i < thread->desc->num_fuse_corners; i++, fuse++)
		seq_printf(s, "fuse %d - uV=[%d %d %d] quot=%d freq=%llu\n",
			   i, fuse->min_uV, fuse->uV, fuse->max_uV,
			   fuse->quot, fuse->max_freq);

	reg = cpr_read(thread, CPR3_REG_RESULT0(tid));
	seq_printf(s, "cpr_result_0 = 0x%x\n  [", reg);
	seq_printf(s, "busy = %lu, ", FIELD_GET(CPR3_RESULT0_BUSY_MASK, reg));
	seq_printf(s, "step_dn = %lu, ", FIELD_GET(CPR3_RESULT0_STEP_DN_MASK, reg));
	seq_printf(s, "step_up = %lu, ", FIELD_GET(CPR3_RESULT0_STEP_UP_MASK, reg));
	seq_printf(s, "error_steps = %lu, ", FIELD_GET(CPR3_RESULT0_ERROR_STEPS_MASK, reg));
	seq_printf(s, "error = %lu, ", FIELD_GET(CPR3_RESULT0_ERROR_MASK, reg));
	seq_printf(s, "negative = %lu", FIELD_GET(CPR3_RESULT0_NEG_MASK, reg));
	seq_puts(s, "]\n");

	reg = cpr_read(thread, CPR3_REG_RESULT1(tid));
	seq_printf(s, "cpr_result_1 = 0x%x\n  [", reg);
	seq_printf(s, "quot_min = %lu, ", FIELD_GET(CPR3_RESULT1_QUOT_MIN_MASK, reg));
	seq_printf(s, "quot_max = %lu, ", FIELD_GET(CPR3_RESULT1_QUOT_MAX_MASK, reg));
	seq_printf(s, "ro_min = %lu, ", FIELD_GET(CPR3_RESULT1_RO_MIN_MASK, reg));
	seq_printf(s, "ro_max = %lu", FIELD_GET(CPR3_RESULT1_RO_MAX_MASK, reg));
	seq_puts(s, "]\n");

	reg = cpr_read(thread, CPR3_REG_RESULT2(tid));
	seq_printf(s, "cpr_result_2 = 0x%x\n  [", reg);
	seq_printf(s, "qout_step_min = %lu, ", FIELD_GET(CPR3_RESULT2_STEP_QUOT_MIN_MASK, reg));
	seq_printf(s, "qout_step_max = %lu, ", FIELD_GET(CPR3_RESULT2_STEP_QUOT_MAX_MASK, reg));
	seq_printf(s, "sensor_min = %lu, ", FIELD_GET(CPR3_RESULT2_SENSOR_MIN_MASK, reg));
	seq_printf(s, "sensor_max = %lu", FIELD_GET(CPR3_RESULT2_SENSOR_MAX_MASK, reg));
	seq_puts(s, "]\n");

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(cpr3_debug_info);

static void cpr3_debugfs_init(struct cpr_drv *drv)
{
	int i;

	drv->debugfs = debugfs_create_dir("qcom_cpr3", NULL);

	for (i = 0; i < drv->desc->num_threads; i++) {
		char buf[50];

		snprintf(buf, sizeof(buf), "thread%d", i);

		debugfs_create_file(buf, 0444, drv->debugfs, &drv->threads[i],
				    &cpr3_debug_info_fops);
	}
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
	bool pd_registered = false;
	int ret, i;

	thread->id = tid;
	thread->drv = drv;
	thread->desc = tdesc;
	thread->fuse_corners = devm_kcalloc(drv->dev,
					    tdesc->num_fuse_corners +
					    drv->extra_corners,
					    sizeof(*thread->fuse_corners),
					    GFP_KERNEL);
	if (!thread->fuse_corners)
		return -ENOMEM;

	thread->cpr_fuses = cpr_get_fuses(drv->dev, tid,
					  tdesc->num_fuse_corners);
	if (IS_ERR(thread->cpr_fuses))
		return PTR_ERR(thread->cpr_fuses);

	ret = cpr_populate_ring_osc_idx(thread->drv->dev, thread->fuse_corners,
					thread->cpr_fuses,
					tdesc->num_fuse_corners);
	if (ret)
		return ret;

	ret = cpr_fuse_corner_init(thread);
	if (ret)
		return ret;

	thread->pd.name = devm_kasprintf(drv->dev, GFP_KERNEL,
					 "%s_thread%d",
					 drv->dev->of_node->full_name,
					 thread->id);
	if (!thread->pd.name)
		return -EINVAL;

	thread->pd.power_off = cpr_power_off;
	thread->pd.power_on = cpr_power_on;
	thread->pd.attach_dev = cpr_pd_attach_dev;
	thread->pd.detach_dev = cpr_pd_detach_dev;

	/* CPR-Hardened performance states are managed in firmware */
	if (desc->cpr_type == CTRL_TYPE_CPRH)
		thread->pd.set_performance_state = cprh_dummy_set_performance_state;
	else
		thread->pd.set_performance_state = cpr_set_performance_state;

	/* Anything later than CPR1 must be always-on for now */
	thread->pd.flags = GENPD_FLAG_ALWAYS_ON;

	drv->cell_data.domains[tid] = &thread->pd;

	ret = pm_genpd_init(&thread->pd, NULL, false);
	if (ret < 0)
		goto fail;
	else
		pd_registered = true;

	/* On CPRhardened, the interrupts are managed in firmware */
	if (desc->cpr_type != CTRL_TYPE_CPRH) {
		INIT_WORK(&thread->restart_work, cpr_restart_worker);

		ret = devm_request_threaded_irq(drv->dev, drv->irq,
						NULL, cpr_irq_handler,
						IRQF_ONESHOT |
						IRQF_TRIGGER_RISING,
						"cpr", drv);
		if (ret)
			goto fail;
	}

	return 0;

fail:
	/* Unregister all previously registered genpds */
	for (i = tid - pd_registered; i >= 0; i--)
		pm_genpd_remove(&drv->threads[i].pd);

	return ret;
}

/**
 * cpr3_resources_init() - Initialize resources used by this driver
 * @pdev: Platform device
 * @drv:  Main driver structure
 *
 * Return: Zero for success, negative number on error
 */
static int cpr3_resources_init(struct platform_device *pdev,
			       struct cpr_drv *drv)
{
	const struct cpr_desc *desc = drv->desc;
	struct cpr_thread *threads = drv->threads;
	unsigned int i;
	u8 cid_mask = 0;

	/*
	 * Here, we are accounting for the following usecases:
	 * - One controller
	 *   - One or multiple threads on the same iospace
	 *
	 * - Multiple controllers
	 *   - Each controller has its own iospace and each
	 *     may have one or multiple threads in their
	 *     parent controller's iospace
	 *
	 * Then, to avoid complicating the code for no reason,
	 * this also needs a mandatory order in the list of
	 * threads which implies that all of them from the same
	 * controllers are specified sequentially. As an example:
	 *
	 *      C0-T0, C0-T1...C0-Tn, C1-T0, C1-T1...C1-Tn
	 */
	for (i = 0; i < desc->num_threads; i++) {
		u8 cid = desc->threads[i]->controller_id;

		if (cid_mask & BIT(cid)) {
			if (desc->threads[i - 1]->controller_id != cid) {
				dev_err(drv->dev, "Bad threads order. Please fix!\n");
				return -EINVAL;
			}
			threads[i].base = threads[i - 1].base;
			continue;
		}
		threads[i].base = devm_platform_ioremap_resource(pdev, cid);
		if (IS_ERR(threads[i].base))
			return PTR_ERR(threads[i].base);
		cid_mask |= BIT(cid);
	}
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
		return dev_err_probe(dev, -EINVAL, "Couldn't get match data\n");

	desc = data->cpr_desc;

	/* CPRh disallows MEM-ACC access from the HLOS */
	if (!(data->acc_desc || desc->cpr_type == CTRL_TYPE_CPRH))
		return dev_err_probe(dev, -EINVAL, "Invalid ACC data\n");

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

	mutex_init(&drv->lock);

	if (data->acc_desc) {
		drv->acc_desc = data->acc_desc;

		np = of_parse_phandle(dev->of_node, "qcom,acc", 0);
		if (!np)
			return dev_err_probe(dev, -ENODEV, "Couldn't get ACC phandle\n");

		drv->tcsr = syscon_node_to_regmap(np);
		of_node_put(np);
		if (IS_ERR(drv->tcsr))
			return dev_err_probe(dev, PTR_ERR(drv->tcsr),
					     "Couldn't get regmap from ACC\n");
	}

	ret = cpr3_resources_init(pdev, drv);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't initialize CPR resources\n");

	drv->irq = platform_get_irq_optional(pdev, 0);
	if (desc->cpr_type != CTRL_TYPE_CPRH && drv->irq < 0)
		return dev_err_probe(dev, -EINVAL, "Couldn't get IRQ\n");

	/* On CPRhardened, vreg access it not allowed */
	drv->vreg = devm_regulator_get_optional(dev, "vdd");
	if (desc->cpr_type != CTRL_TYPE_CPRH && IS_ERR(drv->vreg))
		return dev_err_probe(dev, PTR_ERR(drv->vreg), "Couldn't get regulator\n");

	/*
	 * On at least CPRhardened, vreg is unaccessible and there is no
	 * way to read linear step from that regulator, hence it is hardcoded
	 * in the driver;
	 * When the vreg_step is not declared in the cpr data (or is zero),
	 * then having access to the vreg regulator is mandatory, as this
	 * will be retrieved through the regulator API.
	 */
	if (desc->vreg_step_fixed)
		drv->vreg_step = desc->vreg_step_fixed;
	else
		drv->vreg_step = regulator_get_linear_step(drv->vreg);

	if (!drv->vreg_step)
		return dev_err_probe(dev, -EINVAL, "Couldn't get regulator step\n");

	/*
	 * Initialize fuse corners, since it simply depends
	 * on data in efuses.
	 * Everything related to (virtual) corners has to be
	 * initialized after attaching to the power domain,
	 * since it depends on the CPU's OPP table.
	 */
	ret = nvmem_cell_read_variable_le_u32(dev, "cpr_fuse_revision", &drv->fusing_rev);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't get revision fuse\n");

	ret = nvmem_cell_read_variable_le_u32(dev, "cpr_force_highest_corner",
					      &drv->force_highest_corner);
	if (ret && ret != -ENOENT)
		return dev_err_probe(dev, ret, "Couldn't get force highest corner fuse\n");

	ret = nvmem_cell_read_variable_le_u32(dev, "cpr_speed_bin", &drv->speed_bin);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't get speedbin fuse\n");

	/*
	 * Some SoCs require extra corners for MEM-ACC or APM: if
	 * the related parameters have been specified, then reserve
	 * a corner for the APM and/or MEM-ACC crossover, used by
	 * OSM and CPRh HW to set the supply voltage during the APM
	 * and/or MEM-ACC switch routine.
	 */
	if (desc->cpr_type == CTRL_TYPE_CPRH) {
		if (desc->apm_crossover && desc->apm_hysteresis >= 0)
			drv->extra_corners++;

		if (desc->mem_acc_threshold)
			drv->extra_corners++;
	}

	/* Initialize all threads */
	for (i = 0; i < desc->num_threads; i++) {
		ret = cpr_thread_init(drv, i);
		if (ret)
			return dev_err_probe(dev, ret, "Couldn't initialize CPR threads\n");
	}

	/* Initialize global parameters */
	ret = cpr3_init_parameters(drv);
	if (ret)
		goto unreg_genpd;

	/* Write initial configuration on all threads */
	for (i = 0; i < desc->num_threads; i++) {
		ret = cpr_configure(&drv->threads[i]);
		if (ret)
			goto unreg_genpd;
	}

	ret = of_genpd_add_provider_onecell(dev->of_node, &drv->cell_data);
	if (ret)
		goto unreg_genpd;

	platform_set_drvdata(pdev, drv);
	cpr3_debugfs_init(drv);

	return 0;

unreg_genpd:
	/* Clean up genpds */
	for (i = desc->num_threads - 1; i >= 0; i--)
		pm_genpd_remove(&drv->threads[i].pd);

	return dev_err_probe(dev, ret, "Error initializing CPR\n");
}

static void cpr_remove(struct platform_device *pdev)
{
	struct cpr_drv *drv = platform_get_drvdata(pdev);
	int i;

	of_genpd_del_provider(pdev->dev.of_node);

	for (i = 0; i < drv->desc->num_threads; i++) {
		cpr_ctl_disable(&drv->threads[i]);
		cpr_irq_set(&drv->threads[i], 0);
		pm_genpd_remove(&drv->threads[i].pd);
	}

	debugfs_remove_recursive(drv->debugfs);
}

static void cprh_set_loop(struct cpr_drv *drv, bool enable)
{
	int i;

	if (drv->desc->cpr_type != CTRL_TYPE_CPRH)
		return;

	mutex_lock(&drv->lock);
	for (i = 0; i < drv->desc->num_threads; i++) {
		struct cpr_thread *thread = &drv->threads[i];

		if (thread->attached_cpu_dev)
			cpr_masked_write(thread, CPR3_REG_CPR_CTL,
					 CPR3_CPR_CTL_LOOP_EN_MASK,
					 enable ? CPR3_CPR_CTL_LOOP_EN_MASK : 0);
	}
	mutex_unlock(&drv->lock);
}

static int cpr_suspend(struct device *dev)
{
	cprh_set_loop(dev_get_drvdata(dev), false);

	return 0;
}

static int cpr_resume(struct device *dev)
{
	cprh_set_loop(dev_get_drvdata(dev), true);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cpr3_pm_ops, cpr_suspend, cpr_resume);

static const struct of_device_id cpr3_match_table[] = {
	{ .compatible = "qcom,msm8998-cprh", .data = &msm8998_cpr_acc_desc },
	{ .compatible = "qcom,sdm630-cprh", .data = &sdm630_cpr_acc_desc },
	{ .compatible = "qcom,sdm660-cprh", .data = &sdm660_cpr_acc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, cpr3_match_table);

static struct platform_driver cpr3_driver = {
	.probe		= cpr_probe,
	.remove		= cpr_remove,
	.driver		= {
		.name	= "qcom-cpr3",
		.of_match_table = cpr3_match_table,
		.pm	= pm_sleep_ptr(&cpr3_pm_ops),
	},
};
module_platform_driver(cpr3_driver)

MODULE_DESCRIPTION("Core Power Reduction (CPR) v3/v4 driver");
MODULE_LICENSE("GPL");
