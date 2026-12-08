/*
 * Multi-source I2C Accelerometer driver (LIS3DH / BMI160 / LSM6DS3)
 * for MTK sensors-1.0 (OPPO A1601)
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/of.h>
#include "accel.h"
#include "hwmsensor.h"
#include "hwmsen_helper.h"

/* BMI160 registers */
#define BMI160_REG_CHIP_ID   0x00
#define BMI160_CHIP_ID       0xD1
#define BMI160_REG_ACC_DATA  0x12
#define BMI160_REG_ACC_CONF  0x40
#define BMI160_REG_ACC_RANGE 0x41
#define BMI160_REG_CMD       0x7E

/* LSM6DS3 registers */
#define LSM6DS3_REG_WHOAMI   0x0F
#define LSM6DS3_WHOAMI       0x69
#define LSM6DS3_REG_CTRL1_XL 0x10
#define LSM6DS3_REG_CTRL3_C  0x12
#define LSM6DS3_REG_OUTX_XL  0x28

/* LIS3DH registers */
#define LIS3DH_REG_WHOAMI    0x0F
#define LIS3DH_WHOAMI        0x33
#define LIS3DH_REG_CTRL1     0x20
#define LIS3DH_REG_CTRL4     0x23
#define LIS3DH_REG_OUT_X_L   (0x28 | 0x80) /* bit7 = auto-increment */

struct i2c_client *g_imu_i2c_client;
EXPORT_SYMBOL(g_imu_i2c_client);
int g_imu_chip_type; /* 1 = BMI160, 2 = LSM6DS3, 3 = LIS3DH */
EXPORT_SYMBOL(g_imu_chip_type);
DEFINE_MUTEX(g_imu_i2c_lock);
EXPORT_SYMBOL(g_imu_i2c_lock);

static struct hwmsen_convert g_acc_cvt;
static int g_acc_init_flag = -1;

static int imu_acc_open_report_data(int open) { return 0; }

static int imu_acc_enable_nodata(int en)
{
	int ret;

	if (!g_imu_i2c_client)
		return -ENODEV;
	mutex_lock(&g_imu_i2c_lock);
	if (g_imu_chip_type == 1) {
		ret = i2c_smbus_write_byte_data(g_imu_i2c_client, BMI160_REG_CMD,
						en ? 0x11 : 0x10);
		msleep(5);
	} else if (g_imu_chip_type == 2) {
		ret = i2c_smbus_write_byte_data(g_imu_i2c_client, LSM6DS3_REG_CTRL1_XL,
						en ? 0x48 : 0x00);
	} else {
		ret = i2c_smbus_write_byte_data(g_imu_i2c_client, LIS3DH_REG_CTRL1,
						en ? 0x57 : 0x00);
	}
	mutex_unlock(&g_imu_i2c_lock);
	return ret;
}

static int imu_acc_set_delay(u64 ns) { return 0; }
static int imu_acc_batch(int flag, int64_t samplingPeriodNs, int64_t maxBatchReportLatencyNs) { return 0; }
static int imu_acc_flush(void) { return acc_flush_report(); }

static int imu_acc_get_data(int *x, int *y, int *z, int *status)
{
	u8 buf[6];
	s16 raw[3];
	int mapped[3];
	u8 reg;

	if (!g_imu_i2c_client)
		return -ENODEV;

	if (g_imu_chip_type == 1)
		reg = BMI160_REG_ACC_DATA;
	else if (g_imu_chip_type == 2)
		reg = LSM6DS3_REG_OUTX_XL;
	else
		reg = LIS3DH_REG_OUT_X_L;

	mutex_lock(&g_imu_i2c_lock);
	if (i2c_smbus_read_i2c_block_data(g_imu_i2c_client, reg, 6, buf) < 0) {
		mutex_unlock(&g_imu_i2c_lock);
		return -EIO;
	}
	mutex_unlock(&g_imu_i2c_lock);

	raw[0] = (s16)((buf[1] << 8) | buf[0]);
	raw[1] = (s16)((buf[3] << 8) | buf[2]);
	raw[2] = (s16)((buf[5] << 8) | buf[4]);

	if (g_imu_chip_type == 3) {
		/* LIS3DH +/-2g HR=1: 12-bit left-justified, 1 mg/LSB (1000 LSB/g) */
		mapped[g_acc_cvt.map[0]] = g_acc_cvt.sign[0] * ((((int)raw[0] >> 4) * GRAVITY_EARTH_1000) / 1000);
		mapped[g_acc_cvt.map[1]] = g_acc_cvt.sign[1] * ((((int)raw[1] >> 4) * GRAVITY_EARTH_1000) / 1000);
		mapped[g_acc_cvt.map[2]] = g_acc_cvt.sign[2] * ((((int)raw[2] >> 4) * GRAVITY_EARTH_1000) / 1000);
	} else {
		/* BMI160 / LSM6DS3 +/-4g: 8192 LSB/g */
		mapped[g_acc_cvt.map[0]] = g_acc_cvt.sign[0] * (((int)raw[0] * GRAVITY_EARTH_1000) / 8192);
		mapped[g_acc_cvt.map[1]] = g_acc_cvt.sign[1] * (((int)raw[1] * GRAVITY_EARTH_1000) / 8192);
		mapped[g_acc_cvt.map[2]] = g_acc_cvt.sign[2] * (((int)raw[2] * GRAVITY_EARTH_1000) / 8192);
	}

	*x = mapped[0];
	*y = mapped[1];
	*z = mapped[2];
	*status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

static int imu_acc_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct acc_control_path ctl = {0};
	struct acc_data_path data = {0};
	int chip_id, err, dir = 6;
	unsigned short orig_addr = client->addr;

	/* 1. Try LIS3DH at 0x19 and 0x18 (OPPO A1601 primary) */
	client->addr = 0x19;
	chip_id = i2c_smbus_read_byte_data(client, LIS3DH_REG_WHOAMI);
	if (chip_id != LIS3DH_WHOAMI) {
		client->addr = 0x18;
		chip_id = i2c_smbus_read_byte_data(client, LIS3DH_REG_WHOAMI);
	}
	if (chip_id == LIS3DH_WHOAMI) {
		g_imu_chip_type = 3;
		dir = 6;
		pr_info("imu_acc: detected LIS3DH at 0x%02x (WHOAMI=0x%02x)\n", client->addr, chip_id);
	} else {
		/* 2. Try BMI160 at 0x68 and 0x69 */
		client->addr = 0x68;
		chip_id = i2c_smbus_read_byte_data(client, BMI160_REG_CHIP_ID);
		if (chip_id != BMI160_CHIP_ID) {
			client->addr = 0x69;
			chip_id = i2c_smbus_read_byte_data(client, BMI160_REG_CHIP_ID);
		}
		if (chip_id == BMI160_CHIP_ID) {
			g_imu_chip_type = 1;
			dir = 5;
			pr_info("imu_acc: detected BMI160 at 0x%02x (ID=0x%02x)\n", client->addr, chip_id);
		} else {
			/* 3. Try LSM6DS3 at 0x6A and 0x6B */
			client->addr = 0x6A;
			chip_id = i2c_smbus_read_byte_data(client, LSM6DS3_REG_WHOAMI);
			if (chip_id != LSM6DS3_WHOAMI) {
				client->addr = 0x6B;
				chip_id = i2c_smbus_read_byte_data(client, LSM6DS3_REG_WHOAMI);
			}
			if (chip_id == LSM6DS3_WHOAMI) {
				g_imu_chip_type = 2;
				dir = 4;
				pr_info("imu_acc: detected LSM6DS3 at 0x%02x (WHOAMI=0x%02x)\n", client->addr, chip_id);
			} else {
				client->addr = orig_addr;
				pr_err("imu_acc: no LIS3DH/BMI160/LSM6DS3 found on I2C1\n");
				return -ENODEV;
			}
		}
	}

	g_imu_i2c_client = client;
	hwmsen_get_convert(dir, &g_acc_cvt);

	if (g_imu_chip_type == 1) {
		i2c_smbus_write_byte_data(client, BMI160_REG_CMD, 0xB6);
		msleep(50);
		i2c_smbus_write_byte_data(client, BMI160_REG_ACC_CONF, 0x28);
		i2c_smbus_write_byte_data(client, BMI160_REG_ACC_RANGE, 0x05);
		i2c_smbus_write_byte_data(client, BMI160_REG_CMD, 0x11);
		msleep(10);
	} else if (g_imu_chip_type == 2) {
		i2c_smbus_write_byte_data(client, LSM6DS3_REG_CTRL3_C, 0x44);
		i2c_smbus_write_byte_data(client, LSM6DS3_REG_CTRL1_XL, 0x48);
	} else {
		/* LIS3DH: BDU=1, +/-2g, HR=1 (0x88), ODR=100Hz XYZ enabled (0x57) */
		i2c_smbus_write_byte_data(client, LIS3DH_REG_CTRL4, 0x88);
		i2c_smbus_write_byte_data(client, LIS3DH_REG_CTRL1, 0x57);
	}

	ctl.open_report_data = imu_acc_open_report_data;
	ctl.enable_nodata = imu_acc_enable_nodata;
	ctl.set_delay = imu_acc_set_delay;
	ctl.batch = imu_acc_batch;
	ctl.flush = imu_acc_flush;
	ctl.is_report_input_direct = false;
	ctl.is_support_batch = false;

	err = acc_register_control_path(&ctl);
	if (err) {
		pr_err("imu_acc: acc_register_control_path err=%d\n", err);
		return err;
	}
	data.get_data = imu_acc_get_data;
	data.vender_div = 1000;
	err = acc_register_data_path(&data);
	if (err) {
		pr_err("imu_acc: acc_register_data_path err=%d\n", err);
		return err;
	}

	g_acc_init_flag = 0;
	pr_info("imu_acc: accelerometer registered OK (chip=%d, dir=%d)\n", g_imu_chip_type, dir);
	return 0;
}

static int imu_acc_i2c_remove(struct i2c_client *client)
{
	g_imu_i2c_client = NULL;
	return 0;
}

static const struct i2c_device_id imu_acc_id[] = {
	{ "gyro", 0 },
	{ "bmi160_acc", 0 },
	{ }
};

static const struct of_device_id imu_acc_of_match[] = {
	{ .compatible = "mediatek,gyro" },
	{ .compatible = "mediatek,gsensor" },
	{ .compatible = "mediatek,bmi160_acc" },
	{ }
};

static struct i2c_driver imu_acc_i2c_driver = {
	.driver = {
		.name = "bmi160_acc",
		.of_match_table = imu_acc_of_match,
	},
	.probe = imu_acc_i2c_probe,
	.remove = imu_acc_i2c_remove,
	.id_table = imu_acc_id,
};

static int imu_acc_local_init(void)
{
	if (i2c_add_driver(&imu_acc_i2c_driver))
		return -1;
	if (g_acc_init_flag < 0)
		return -1;
	return 0;
}

static int imu_acc_local_uninit(void)
{
	i2c_del_driver(&imu_acc_i2c_driver);
	return 0;
}

static struct acc_init_info imu_acc_init_info = {
	.name = "bmi160_acc",
	.init = imu_acc_local_init,
	.uninit = imu_acc_local_uninit,
};

static int __init imu_acc_init(void)
{
	acc_driver_add(&imu_acc_init_info);
	return 0;
}

static void __exit imu_acc_exit(void)
{
}

module_init(imu_acc_init);
module_exit(imu_acc_exit);
MODULE_LICENSE("GPL");
