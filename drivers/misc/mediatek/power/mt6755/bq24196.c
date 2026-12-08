#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <asm/uaccess.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/workqueue.h>
#include <linux/kobject.h>

#include <linux/platform_device.h>
#include <asm/atomic.h>
#ifdef CONFIG_OF
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#endif










#include "bq24196.h"
#include <mach/mt_charging.h>
#include <mt-plat/charging.h>
#include <mt-plat/battery_common.h>

#if defined(CONFIG_MTK_FPGA)
#else

#endif

/**********************************************************
  *
  *   [I2C Slave Setting]
  *
  *********************************************************/
#define BQ24196_SLAVE_ADDR_WRITE   0xD6
#define BQ24196_SLAVE_ADDR_READ    0xD7

#ifdef I2C_SWITHING_CHARGER_CHANNEL
#define BQ24196_BUSNUM I2C_SWITHING_CHARGER_CHANNEL
#else
#define BQ24196_BUSNUM 0
#endif

static struct i2c_client *new_client;
static const struct i2c_device_id bq24196_i2c_id[] = { {"bq24196", 0}, {} };

kal_bool chargin_hw_init_done = false;
static int bq24196_driver_probe(struct i2c_client *client, const struct i2c_device_id *id);

static void bq24196_shutdown(struct i2c_client *client)
{
	pr_debug("[bq24196_shutdown] driver shutdown\n");
	bq24196_set_chg_config(0x0);	/* charger disable */
}


#ifdef CONFIG_OF
static const struct of_device_id bq24196_of_match[] = {
	{.compatible = "oppo,bq24196-charger"},
	{},
};

MODULE_DEVICE_TABLE(of, bq24196_of_match);
#endif

static struct i2c_driver bq24196_driver = {
	.driver = {
		   .name = "bq24196",
#ifdef CONFIG_OF
		   .of_match_table = bq24196_of_match,
#endif
		   },
	.probe = bq24196_driver_probe,
	.id_table = bq24196_i2c_id,
	.shutdown = bq24196_shutdown,
};

/**********************************************************
  *
  *   [Global Variable]
  *
  *********************************************************/
unsigned char bq24196_reg[bq24196_REG_NUM] = { 0 };

static DEFINE_MUTEX(bq24196_i2c_access);
/**********************************************************
  *
  *   [I2C Function For Read/Write bq24196]
  *
  *********************************************************/
int bq24196_read_byte(unsigned char cmd, unsigned char *returnData)
{
	int ret;
	struct i2c_msg msgs[2];

	if (!new_client || !new_client->adapter)
		return 0;

	memset(msgs, 0, sizeof(msgs));
	mutex_lock(&bq24196_i2c_access);
	msgs[0].addr = new_client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].timing = 100;
	msgs[1].timing = 100;
	msgs[0].buf = &cmd;
	msgs[1].addr = new_client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = 1;
	msgs[1].buf = returnData;

	ret = i2c_transfer(new_client->adapter, msgs, 2);
	mutex_unlock(&bq24196_i2c_access);
	return (ret == 2) ? 1 : 0;
}

int bq24196_write_byte(unsigned char cmd, unsigned char writeData)
{
	int ret;
	unsigned char buf[2] = { cmd, writeData };
	struct i2c_msg msgs[1];

	if (!new_client || !new_client->adapter)
		return 0;

	memset(msgs, 0, sizeof(msgs));
	mutex_lock(&bq24196_i2c_access);
	msgs[0].addr = new_client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2;
	msgs[0].timing = 100;
	msgs[0].buf = buf;

	ret = i2c_transfer(new_client->adapter, msgs, 1);
	mutex_unlock(&bq24196_i2c_access);
	return (ret == 1) ? 1 : 0;
}

/**********************************************************
  *
  *   [Read / Write Function]
  *
  *********************************************************/
unsigned int bq24196_read_interface(unsigned char RegNum, unsigned char *val, unsigned char MASK,
				  unsigned char SHIFT)
{
	unsigned char bq24196_reg = 0;
	int ret = 0;

	pr_debug("--------------------------------------------------\n");

	ret = bq24196_read_byte(RegNum, &bq24196_reg);
	pr_debug("[bq24196_read_interface] Reg[%x]=0x%x\n", RegNum, bq24196_reg);

	bq24196_reg &= (MASK << SHIFT);
	*val = (bq24196_reg >> SHIFT);
	pr_debug("[bq24196_read_interface] Val=0x%x\n", *val);

	return ret;
}

unsigned int bq24196_config_interface(unsigned char RegNum, unsigned char val, unsigned char MASK,
				    unsigned char SHIFT)
{
	unsigned char bq24196_reg = 0;
	int ret = 0;

	pr_debug("--------------------------------------------------\n");

	ret = bq24196_read_byte(RegNum, &bq24196_reg);
	pr_debug("[bq24196_config_interface] Reg[%x]=0x%x\n", RegNum, bq24196_reg);

	bq24196_reg &= ~(MASK << SHIFT);
	bq24196_reg |= (val << SHIFT);

	ret = bq24196_write_byte(RegNum, bq24196_reg);
	pr_debug("[bq24196_config_interface] Write Reg[%x]=0x%x\n", RegNum, bq24196_reg);

	/* Check */
	/* bq24196_read_byte(RegNum, &bq24196_reg); */
	/* pr_debug("[bq24196_config_interface] Check Reg[%x]=0x%x\n", RegNum, bq24196_reg); */

	return ret;
}

/* write one register directly */
unsigned int bq24196_reg_config_interface(unsigned char RegNum, unsigned char val)
{
	unsigned int ret = 0;

	ret = bq24196_write_byte(RegNum, val);

	return ret;
}

/**********************************************************
  *
  *   [Internal Function]
  *
  *********************************************************/
/* CON0---------------------------------------------------- */

void bq24196_set_en_hiz(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON0),
				       (unsigned char) (val),
				       (unsigned char) (CON0_EN_HIZ_MASK),
				       (unsigned char) (CON0_EN_HIZ_SHIFT)
	    );
}

void bq24196_set_vindpm(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON0),
				       (unsigned char) (val),
				       (unsigned char) (CON0_VINDPM_MASK),
				       (unsigned char) (CON0_VINDPM_SHIFT)
	    );
}

void bq24196_set_iinlim(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON0),
				       (unsigned char) (val),
				       (unsigned char) (CON0_IINLIM_MASK),
				       (unsigned char) (CON0_IINLIM_SHIFT)
	    );
}

/* CON1---------------------------------------------------- */

void bq24196_set_reg_rst(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_REG_RST_MASK),
				       (unsigned char) (CON1_REG_RST_SHIFT)
	    );
}

void bq24196_set_wdt_rst(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_WDT_RST_MASK),
				       (unsigned char) (CON1_WDT_RST_SHIFT)
	    );
}

void bq24196_set_otg_config(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_OTG_CONFIG_MASK),
				       (unsigned char) (CON1_OTG_CONFIG_SHIFT)
	    );
}


void bq24196_set_chg_config(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_CHG_CONFIG_MASK),
				       (unsigned char) (CON1_CHG_CONFIG_SHIFT)
	    );
}


void bq24196_set_sys_min(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_SYS_MIN_MASK),
				       (unsigned char) (CON1_SYS_MIN_SHIFT)
	    );
}

void bq24196_set_boost_lim(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON1),
				       (unsigned char) (val),
				       (unsigned char) (CON1_BOOST_LIM_MASK),
				       (unsigned char) (CON1_BOOST_LIM_SHIFT)
	    );
}

/* CON2---------------------------------------------------- */

void bq24196_set_ichg(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON2),
				       (unsigned char) (val),
				       (unsigned char) (CON2_ICHG_MASK), (unsigned char) (CON2_ICHG_SHIFT)
	    );
}

void bq24196_set_force_20pct(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON2),
				       (unsigned char) (val),
				       (unsigned char) (CON2_FORCE_20PCT_MASK),
				       (unsigned char) (CON2_FORCE_20PCT_SHIFT)
	    );
}

/* CON3---------------------------------------------------- */

void bq24196_set_iprechg(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON3),
				       (unsigned char) (val),
				       (unsigned char) (CON3_IPRECHG_MASK),
				       (unsigned char) (CON3_IPRECHG_SHIFT)
	    );
}

void bq24196_set_iterm(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON3),
				       (unsigned char) (val),
				       (unsigned char) (CON3_ITERM_MASK), (unsigned char) (CON3_ITERM_SHIFT)
	    );
}

/* CON4---------------------------------------------------- */

void bq24196_set_vreg(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON4),
				       (unsigned char) (val),
				       (unsigned char) (CON4_VREG_MASK), (unsigned char) (CON4_VREG_SHIFT)
	    );
}

void bq24196_set_batlowv(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON4),
				       (unsigned char) (val),
				       (unsigned char) (CON4_BATLOWV_MASK),
				       (unsigned char) (CON4_BATLOWV_SHIFT)
	    );
}

void bq24196_set_vrechg(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON4),
				       (unsigned char) (val),
				       (unsigned char) (CON4_VRECHG_MASK),
				       (unsigned char) (CON4_VRECHG_SHIFT)
	    );
}

/* CON5---------------------------------------------------- */

void bq24196_set_en_term(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON5),
				       (unsigned char) (val),
				       (unsigned char) (CON5_EN_TERM_MASK),
				       (unsigned char) (CON5_EN_TERM_SHIFT)
	    );
}

void bq24196_set_term_stat(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON5),
				       (unsigned char) (val),
				       (unsigned char) (CON5_TERM_STAT_MASK),
				       (unsigned char) (CON5_TERM_STAT_SHIFT)
	    );
}

void bq24196_set_watchdog(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON5),
				       (unsigned char) (val),
				       (unsigned char) (CON5_WATCHDOG_MASK),
				       (unsigned char) (CON5_WATCHDOG_SHIFT)
	    );
}

void bq24196_set_en_timer(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON5),
				       (unsigned char) (val),
				       (unsigned char) (CON5_EN_TIMER_MASK),
				       (unsigned char) (CON5_EN_TIMER_SHIFT)
	    );
}

void bq24196_set_chg_timer(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON5),
				       (unsigned char) (val),
				       (unsigned char) (CON5_CHG_TIMER_MASK),
				       (unsigned char) (CON5_CHG_TIMER_SHIFT)
	    );
}

/* CON6---------------------------------------------------- */

void bq24196_set_treg(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON6),
				       (unsigned char) (val),
				       (unsigned char) (CON6_TREG_MASK), (unsigned char) (CON6_TREG_SHIFT)
	    );
}

/* CON7---------------------------------------------------- */

void bq24196_set_tmr2x_en(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON7),
				       (unsigned char) (val),
				       (unsigned char) (CON7_TMR2X_EN_MASK),
				       (unsigned char) (CON7_TMR2X_EN_SHIFT)
	    );
}

void bq24196_set_batfet_disable(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON7),
				       (unsigned char) (val),
				       (unsigned char) (CON7_BATFET_Disable_MASK),
				       (unsigned char) (CON7_BATFET_Disable_SHIFT)
	    );
}

void bq24196_set_int_mask(unsigned int val)
{
	unsigned int ret = 0;

	ret = bq24196_config_interface((unsigned char) (bq24196_CON7),
				       (unsigned char) (val),
				       (unsigned char) (CON7_INT_MASK_MASK),
				       (unsigned char) (CON7_INT_MASK_SHIFT)
	    );
}

/* CON8---------------------------------------------------- */

unsigned int bq24196_get_system_status(void)
{
	unsigned int ret = 0;
	unsigned char val = 0;

	ret = bq24196_read_interface((unsigned char) (bq24196_CON8),
				     (&val), (unsigned char) (0xFF), (unsigned char) (0x0)
	    );
	return val;
}

unsigned int bq24196_get_vbus_stat(void)
{
	unsigned int ret = 0;
	unsigned char val = 0;

	ret = bq24196_read_interface((unsigned char) (bq24196_CON8),
				     (&val),
				     (unsigned char) (CON8_VBUS_STAT_MASK),
				     (unsigned char) (CON8_VBUS_STAT_SHIFT)
	    );
	return val;
}

unsigned int bq24196_get_chrg_stat(void)
{
	unsigned int ret = 0;
	unsigned char val = 0;

	ret = bq24196_read_interface((unsigned char) (bq24196_CON8),
				     (&val),
				     (unsigned char) (CON8_CHRG_STAT_MASK),
				     (unsigned char) (CON8_CHRG_STAT_SHIFT)
	    );
	return val;
}

unsigned int bq24196_get_vsys_stat(void)
{
	unsigned int ret = 0;
	unsigned char val = 0;

	ret = bq24196_read_interface((unsigned char) (bq24196_CON8),
				     (&val),
				     (unsigned char) (CON8_VSYS_STAT_MASK),
				     (unsigned char) (CON8_VSYS_STAT_SHIFT)
	    );
	return val;
}

/**********************************************************
  *
  *   [Internal Function]
  *
  *********************************************************/
void bq24196_dump_register(void)
{
	unsigned char i = 0;
	pr_debug("[bq24196] ");
	for (i = 0; i < bq24196_REG_NUM; i++) {
		bq24196_read_byte(i, &bq24196_reg[i]);
		pr_debug("[0x%x]=0x%x ", i, bq24196_reg[i]);
	}
	pr_debug("\n");
}

static int bq24196_driver_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	unsigned char reg0a = 0;

	new_client = client;
	bq24196_read_byte(0x0A, &reg0a);
	bq24196_dump_register();
	chargin_hw_init_done = true;
	pr_info("[bq24196] probe OK at addr 0x%x, REG0A=0x%02x\n", client->addr, reg0a);
	return 0;
}

/**********************************************************
  *
  *   [platform_driver API]
  *
  *********************************************************/
unsigned char g_reg_value_bq24196 = 0;
static ssize_t show_bq24196_access(struct device *dev, struct device_attribute *attr, char *buf)
{
	pr_debug("[show_bq24196_access] 0x%x\n", g_reg_value_bq24196);
	return sprintf(buf, "%u\n", g_reg_value_bq24196);
}

static ssize_t store_bq24196_access(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t size)
{
	int ret = 0;
	char *pvalue = NULL;
	unsigned int reg_value = 0;
	unsigned int reg_address = 0;

	pr_debug("[store_bq24196_access]\n");

	if (buf != NULL && size != 0) {
		pr_debug("[store_bq24196_access] buf is %s and size is %zu\n", buf, size);
		reg_address = simple_strtoul(buf, &pvalue, 16);

		if (size > 3) {
			reg_value = simple_strtoul((pvalue + 1), NULL, 16);
			pr_debug
			    ("[store_bq24196_access] write bq24196 reg 0x%x with value 0x%x !\n",
			     reg_address, reg_value);
			ret = bq24196_config_interface(reg_address, reg_value, 0xFF, 0x0);
		} else {
			ret = bq24196_read_interface(reg_address, &g_reg_value_bq24196, 0xFF, 0x0);
			pr_debug("[store_bq24196_access] read bq24196 reg 0x%x with value 0x%x !\n",
				 reg_address, g_reg_value_bq24196);
			pr_debug
			    ("[store_bq24196_access] Please use \"cat bq24196_access\" to get value\r\n");
		}
	}
	return size;
}

static DEVICE_ATTR(bq24196_access, 0664, show_bq24196_access, store_bq24196_access);	/* 664 */

static int bq24196_user_space_probe(struct platform_device *dev)
{
	int ret_device_file = 0;

	pr_debug("******** bq24196_user_space_probe!! ********\n");

	ret_device_file = device_create_file(&(dev->dev), &dev_attr_bq24196_access);

	return 0;
}

struct platform_device bq24196_user_space_device = {
	.name = "bq24196-user",
	.id = -1,
};

static struct platform_driver bq24196_user_space_driver = {
	.probe = bq24196_user_space_probe,
	.driver = {
		   .name = "bq24196-user",
		   },
};



static int __init bq24196_subsys_init(void)
{
	int ret = 0;

	pr_debug("[bq24196_init] init start. ch=%d\n", BQ24196_BUSNUM);

	/* registered via DTS */

	if (i2c_add_driver(&bq24196_driver) != 0)
		pr_debug("[bq24196_init] failed to register bq24196 i2c driver.\n");
	else
		pr_debug("[bq24196_init] Success to register bq24196 i2c driver.\n");


	/* bq24196 user space access interface */
	ret = platform_device_register(&bq24196_user_space_device);
	if (ret) {
		pr_debug("****[bq24196_init] Unable to device register(%d)\n", ret);
		return ret;
	}
	ret = platform_driver_register(&bq24196_user_space_driver);
	if (ret) {
		pr_debug("****[bq24196_init] Unable to register driver (%d)\n", ret);
		return ret;
	}

	return 0;
}

static void __exit bq24196_exit(void)
{
	i2c_del_driver(&bq24196_driver);
}

/* module_init(bq24196_init); */
/* module_exit(bq24196_exit); */
subsys_initcall(bq24196_subsys_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("I2C bq24196 Driver");
MODULE_AUTHOR("YT Lee<yt.lee@mediatek.com>");
