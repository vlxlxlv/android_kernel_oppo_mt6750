/*
 * Avago APDS-9921 ALS + Proximity I2C driver for MTK sensors-1.0 (OPPO A1601)
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/of.h>
#include "alsps.h"
#include "hwmsensor.h"

#define APDS9921_REG_MAIN_CTRL     0x00
#define APDS9921_REG_PS_LED        0x01
#define APDS9921_REG_PS_PULSES     0x02
#define APDS9921_REG_PS_MEAS_RATE  0x03
#define APDS9921_REG_ALS_MEAS_RATE 0x04
#define APDS9921_REG_ALS_GAIN      0x05
#define APDS9921_REG_PART_ID       0x06
#define APDS9921_REG_PS_DATA_0     0x08
#define APDS9921_REG_ALS_DATA_0    0x0D

#define APDS9921_PS_EN             0x01
#define APDS9921_ALS_EN            0x02
#define APDS9921_PS_THRES_HIGH     120

static struct i2c_client *g_apds_client;
static DEFINE_MUTEX(g_apds_lock);
static u8 g_main_ctrl;
static int g_apds_init_flag = -1;

static int apds_update_ctrl(u8 bit, bool enable)
{
	int ret;

	if (!g_apds_client)
		return -ENODEV;
	mutex_lock(&g_apds_lock);
	if (enable)
		g_main_ctrl |= bit;
	else
		g_main_ctrl &= ~bit;
	ret = i2c_smbus_write_byte_data(g_apds_client, APDS9921_REG_MAIN_CTRL, g_main_ctrl);
	mutex_unlock(&g_apds_lock);
	return ret;
}

static int apds_als_open_report_data(int open) { return 0; }
static int apds_als_enable_nodata(int en) { return apds_update_ctrl(APDS9921_ALS_EN, !!en); }
static int apds_als_set_delay(u64 ns) { return 0; }
static int apds_als_batch(int flag, int64_t samplingPeriodNs, int64_t maxBatchReportLatencyNs) { return 0; }
static int apds_als_flush(void) { return als_flush_report(); }

static int apds_als_get_data(int *value, int *status)
{
	u8 buf[3];
	int raw;

	if (!g_apds_client)
		return -ENODEV;
	mutex_lock(&g_apds_lock);
	if (i2c_smbus_read_i2c_block_data(g_apds_client, APDS9921_REG_ALS_DATA_0, 3, buf) < 0) {
		mutex_unlock(&g_apds_lock);
		return -EIO;
	}
	mutex_unlock(&g_apds_lock);
	raw = (buf[0] | (buf[1] << 8) | ((buf[2] & 0x0F) << 16));
	/* 18-bit @ 3x gain: approximate lux scaling */
	*value = (raw * 24) / 100;
	*status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

static int apds_ps_open_report_data(int open) { return 0; }
static int apds_ps_enable_nodata(int en) { return apds_update_ctrl(APDS9921_PS_EN, !!en); }
static int apds_ps_set_delay(u64 ns) { return 0; }
static int apds_ps_batch(int flag, int64_t samplingPeriodNs, int64_t maxBatchReportLatencyNs) { return 0; }
static int apds_ps_flush(void) { return ps_flush_report(); }

static int apds_ps_get_data(int *value, int *status)
{
	u8 buf[2];
	int raw;

	if (!g_apds_client)
		return -ENODEV;
	mutex_lock(&g_apds_lock);
	if (i2c_smbus_read_i2c_block_data(g_apds_client, APDS9921_REG_PS_DATA_0, 2, buf) < 0) {
		mutex_unlock(&g_apds_lock);
		return -EIO;
	}
	mutex_unlock(&g_apds_lock);
	raw = (buf[0] | ((buf[1] & 0x07) << 8));
	*value = (raw > APDS9921_PS_THRES_HIGH) ? 0 : 1; /* 0=near, 1=far */
	*status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

static int apds9921_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct als_control_path als_ctl = {0};
	struct als_data_path als_data = {0};
	struct ps_control_path ps_ctl = {0};
	struct ps_data_path ps_data = {0};
	int part_id, err;

	part_id = i2c_smbus_read_byte_data(client, APDS9921_REG_PART_ID);
	if (part_id < 0) {
		pr_err("apds9921: I2C read PART_ID failed (%d) at 0x%02x\n", part_id, client->addr);
		return -ENODEV;
	}
	pr_info("apds9921: probed at 0x%02x, PART_ID=0x%02x\n", client->addr, part_id);

	g_apds_client = client;
	g_main_ctrl = 0;

	i2c_smbus_write_byte_data(client, APDS9921_REG_MAIN_CTRL, 0x00);
	i2c_smbus_write_byte_data(client, APDS9921_REG_PS_LED, 0x36);
	i2c_smbus_write_byte_data(client, APDS9921_REG_PS_PULSES, 0x08);
	i2c_smbus_write_byte_data(client, APDS9921_REG_PS_MEAS_RATE, 0x45);
	i2c_smbus_write_byte_data(client, APDS9921_REG_ALS_MEAS_RATE, 0x22);
	i2c_smbus_write_byte_data(client, APDS9921_REG_ALS_GAIN, 0x01);

	als_ctl.open_report_data = apds_als_open_report_data;
	als_ctl.enable_nodata = apds_als_enable_nodata;
	als_ctl.set_delay = apds_als_set_delay;
	als_ctl.batch = apds_als_batch;
	als_ctl.flush = apds_als_flush;
	als_ctl.is_polling_mode = true;
	als_ctl.is_report_input_direct = false;
	als_ctl.is_support_batch = false;

	err = als_register_control_path(&als_ctl);
	if (err) {
		pr_err("apds9921: als_register_control_path err=%d\n", err);
		return err;
	}
	als_data.get_data = apds_als_get_data;
	als_data.vender_div = 1;
	err = als_register_data_path(&als_data);
	if (err) {
		pr_err("apds9921: als_register_data_path err=%d\n", err);
		return err;
	}

	ps_ctl.open_report_data = apds_ps_open_report_data;
	ps_ctl.enable_nodata = apds_ps_enable_nodata;
	ps_ctl.set_delay = apds_ps_set_delay;
	ps_ctl.batch = apds_ps_batch;
	ps_ctl.flush = apds_ps_flush;
	ps_ctl.is_polling_mode = true;
	ps_ctl.is_report_input_direct = false;
	ps_ctl.is_support_batch = false;

	err = ps_register_control_path(&ps_ctl);
	if (err) {
		pr_err("apds9921: ps_register_control_path err=%d\n", err);
		return err;
	}
	ps_data.get_data = apds_ps_get_data;
	ps_data.vender_div = 1;
	err = ps_register_data_path(&ps_data);
	if (err) {
		pr_err("apds9921: ps_register_data_path err=%d\n", err);
		return err;
	}

	g_apds_init_flag = 0;
	pr_info("apds9921: ALS + PS registered OK\n");
	return 0;
}

static int apds9921_i2c_remove(struct i2c_client *client)
{
	g_apds_client = NULL;
	return 0;
}

static const struct i2c_device_id apds9921_id[] = {
	{ "apds9921", 0 },
	{ }
};

static const struct of_device_id apds9921_of_match[] = {
	{ .compatible = "mediatek,apds9921" },
	{ }
};

static struct i2c_driver apds9921_i2c_driver = {
	.driver = {
		.name = "apds9921",
		.of_match_table = apds9921_of_match,
	},
	.probe = apds9921_i2c_probe,
	.remove = apds9921_i2c_remove,
	.id_table = apds9921_id,
};

static int apds9921_local_init(void)
{
	if (i2c_add_driver(&apds9921_i2c_driver)) {
		pr_err("apds9921: i2c_add_driver failed\n");
		return -1;
	}
	if (g_apds_init_flag < 0)
		return -1;
	return 0;
}

static int apds9921_local_uninit(void)
{
	i2c_del_driver(&apds9921_i2c_driver);
	return 0;
}

static struct alsps_init_info apds9921_init_info = {
	.name = "apds9921",
	.init = apds9921_local_init,
	.uninit = apds9921_local_uninit,
};

static int __init apds9921_init(void)
{
	alsps_driver_add(&apds9921_init_info);
	return 0;
}

static void __exit apds9921_exit(void)
{
}

module_init(apds9921_init);
module_exit(apds9921_exit);
MODULE_LICENSE("GPL");
