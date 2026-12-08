#define DEGREE_TO_RAD 7506
/*
 * Bosch BMI160 / ST LSM6DS3 6-axis IMU I2C Gyroscope driver
 * for MTK sensors-1.0 (OPPO A1601) - shares I2C client with bmi160_acc.c
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include "gyroscope.h"
#include "hwmsensor.h"
#include "hwmsen_helper.h"

#define BMI160_REG_GYR_DATA  0x0C
#define BMI160_REG_GYR_CONF  0x42
#define BMI160_REG_GYR_RANGE 0x43
#define BMI160_REG_CMD       0x7E

#define LSM6DS3_REG_CTRL2_G  0x11
#define LSM6DS3_REG_OUTX_G   0x22

extern struct i2c_client *g_imu_i2c_client;
extern int g_imu_chip_type;
extern struct mutex g_imu_i2c_lock;

static struct hwmsen_convert g_gyro_cvt;

static int imu_gyro_open_report_data(int open) { return 0; }

static int imu_gyro_enable_nodata(int en)
{
	int ret;

	if (!g_imu_i2c_client)
		return -ENODEV;
	mutex_lock(&g_imu_i2c_lock);
	if (g_imu_chip_type == 1) {
		ret = i2c_smbus_write_byte_data(g_imu_i2c_client, BMI160_REG_CMD,
						en ? 0x15 : 0x14);
		msleep(50);
	} else {
		ret = i2c_smbus_write_byte_data(g_imu_i2c_client, LSM6DS3_REG_CTRL2_G,
						en ? 0x4C : 0x00);
	}
	mutex_unlock(&g_imu_i2c_lock);
	return ret;
}

static int imu_gyro_set_delay(u64 ns) { return 0; }
static int imu_gyro_batch(int flag, int64_t samplingPeriodNs, int64_t maxBatchReportLatencyNs) { return 0; }
static int imu_gyro_flush(void) { return gyro_flush_report(); }

static int imu_gyro_get_data(int *x, int *y, int *z, int *status)
{
	u8 buf[6];
	s16 raw[3];
	int dps[3];
	int mapped[3];
	u8 reg = (g_imu_chip_type == 1) ? BMI160_REG_GYR_DATA : LSM6DS3_REG_OUTX_G;

	if (!g_imu_i2c_client)
		return -ENODEV;
	mutex_lock(&g_imu_i2c_lock);
	if (i2c_smbus_read_i2c_block_data(g_imu_i2c_client, reg, 6, buf) < 0) {
		mutex_unlock(&g_imu_i2c_lock);
		return -EIO;
	}
	mutex_unlock(&g_imu_i2c_lock);

	raw[0] = (s16)((buf[1] << 8) | buf[0]);
	raw[1] = (s16)((buf[3] << 8) | buf[2]);
	raw[2] = (s16)((buf[5] << 8) | buf[4]);

	/* Convert to mdps * 131 / 1000 matching DEGREE_TO_RAD vender_div (131 LSB/dps) */
	if (g_imu_chip_type == 1) {
		/* BMI160 +/-2000dps: 16.384 LSB/dps -> scale by 8 -> ~131 LSB/dps */
		dps[0] = ((int)raw[0] * 131) / 16;
		dps[1] = ((int)raw[1] * 131) / 16;
		dps[2] = ((int)raw[2] * 131) / 16;
	} else {
		/* LSM6DS3 +/-2000dps: 70 mdps/LSB -> raw * 70 * 131 / 1000 */
		dps[0] = ((int)raw[0] * 70 * 131) / 1000;
		dps[1] = ((int)raw[1] * 70 * 131) / 1000;
		dps[2] = ((int)raw[2] * 70 * 131) / 1000;
	}

	mapped[g_gyro_cvt.map[0]] = g_gyro_cvt.sign[0] * dps[0];
	mapped[g_gyro_cvt.map[1]] = g_gyro_cvt.sign[1] * dps[1];
	mapped[g_gyro_cvt.map[2]] = g_gyro_cvt.sign[2] * dps[2];

	*x = mapped[0];
	*y = mapped[1];
	*z = mapped[2];
	*status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

static int imu_gyro_local_init(struct platform_device *pdev)
{
	struct gyro_control_path ctl = {0};
	struct gyro_data_path data = {0};
	int err, dir;

	if (!g_imu_i2c_client || (g_imu_chip_type != 1 && g_imu_chip_type != 2)) {
		pr_err("bmi160_gyro: IMU I2C client not probed\n");
		return -ENODEV;
	}

	dir = (g_imu_chip_type == 1) ? 5 : 4;
	hwmsen_get_convert(dir, &g_gyro_cvt);

	mutex_lock(&g_imu_i2c_lock);
	if (g_imu_chip_type == 1) {
		i2c_smbus_write_byte_data(g_imu_i2c_client, BMI160_REG_GYR_CONF, 0x28);
		i2c_smbus_write_byte_data(g_imu_i2c_client, BMI160_REG_GYR_RANGE, 0x00);
		i2c_smbus_write_byte_data(g_imu_i2c_client, BMI160_REG_CMD, 0x15);
		msleep(50);
	} else {
		i2c_smbus_write_byte_data(g_imu_i2c_client, LSM6DS3_REG_CTRL2_G, 0x4C);
	}
	mutex_unlock(&g_imu_i2c_lock);

	ctl.open_report_data = imu_gyro_open_report_data;
	ctl.enable_nodata = imu_gyro_enable_nodata;
	ctl.set_delay = imu_gyro_set_delay;
	ctl.batch = imu_gyro_batch;
	ctl.flush = imu_gyro_flush;
	ctl.is_report_input_direct = false;
	ctl.is_support_batch = false;

	err = gyro_register_control_path(&ctl);
	if (err) {
		pr_err("bmi160_gyro: gyro_register_control_path err=%d\n", err);
		return err;
	}
	data.get_data = imu_gyro_get_data;
	data.vender_div = DEGREE_TO_RAD;
	err = gyro_register_data_path(&data);
	if (err) {
		pr_err("bmi160_gyro: gyro_register_data_path err=%d\n", err);
		return err;
	}

	pr_info("bmi160_gyro: gyroscope registered OK (chip=%d)\n", g_imu_chip_type);
	return 0;
}

static int imu_gyro_local_uninit(void)
{
	return 0;
}

static struct gyro_init_info imu_gyro_init_info = {
	.name = "bmi160_gyro",
	.init = imu_gyro_local_init,
	.uninit = imu_gyro_local_uninit,
};

static int __init imu_gyro_init(void)
{
	gyro_driver_add(&imu_gyro_init_info);
	return 0;
}

static void __exit imu_gyro_exit(void)
{
}

module_init(imu_gyro_init);
module_exit(imu_gyro_exit);
MODULE_LICENSE("GPL");
