/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#define LOG_TAG "LCM"

#ifndef BUILD_LK
#include <linux/string.h>
#include <linux/kernel.h>
#endif

#include "lcm_drv.h"


#ifdef BUILD_LK
#include <platform/upmu_common.h>
#include <platform/mt_gpio.h>
#include <platform/mt_i2c.h>
#include <platform/mt_pmic.h>
#include <string.h>
#elif defined(BUILD_UBOOT)
#include <asm/arch/mt_gpio.h>
#else
/*#include <mach/mt_pm_ldo.h>*/
#ifdef CONFIG_MTK_LEGACY
#include <mach/mt_gpio.h>
#endif
#endif
#ifdef CONFIG_MTK_LEGACY
#include <cust_gpio_usage.h>
#endif
#ifndef CONFIG_FPGA_EARLY_PORTING
#if defined(CONFIG_MTK_LEGACY)
#include <cust_i2c.h>
#endif
#endif

#ifdef BUILD_LK
#define LCM_LOGI(string, args...)  dprintf(0, "[LK/"LOG_TAG"]"string, ##args)
#define LCM_LOGD(string, args...)  dprintf(1, "[LK/"LOG_TAG"]"string, ##args)
#else
#define LCM_LOGI(fmt, args...)  pr_debug("[KERNEL/"LOG_TAG"]"fmt, ##args)
#define LCM_LOGD(fmt, args...)  pr_debug("[KERNEL/"LOG_TAG"]"fmt, ##args)
#endif

#define LCM_ID_NT35695 (0xf5)

static const unsigned int BL_MIN_LEVEL = 20;
static LCM_UTIL_FUNCS lcm_util;


#define SET_RESET_PIN(v)	(lcm_util.set_reset_pin((v)))
#define MDELAY(n)		(lcm_util.mdelay(n))
#define UDELAY(n)		(lcm_util.udelay(n))

#define dsi_set_cmdq_V22(cmdq, cmd, count, ppara, force_update) \
	lcm_util.dsi_set_cmdq_V22(cmdq, cmd, count, ppara, force_update)
#define dsi_set_cmdq_V2(cmd, count, ppara, force_update) \
	lcm_util.dsi_set_cmdq_V2(cmd, count, ppara, force_update)
#define dsi_set_cmdq(pdata, queue_size, force_update) \
		lcm_util.dsi_set_cmdq(pdata, queue_size, force_update)
#define wrtie_cmd(cmd) lcm_util.dsi_write_cmd(cmd)
#define write_regs(addr, pdata, byte_nums) \
		lcm_util.dsi_write_regs(addr, pdata, byte_nums)
#define read_reg(cmd) \
		lcm_util.dsi_dcs_read_lcm_reg(cmd)
#define read_reg_v2(cmd, buffer, buffer_size) \
		lcm_util.dsi_dcs_read_lcm_reg_v2(cmd, buffer, buffer_size)

#define set_gpio_lcd_enp(cmd) \
		lcm_util.set_gpio_lcd_enp_bias(cmd)
#ifndef BUILD_LK
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/i2c.h>
#include <linux/irq.h>
/* #include <linux/jiffies.h> */
/* #include <linux/delay.h> */
#include <linux/uaccess.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/platform_device.h>


#ifndef CONFIG_FPGA_EARLY_PORTING

#define TPS_I2C_BUSNUM  I2C_I2C_LCD_BIAS_CHANNEL	/* for I2C channel 0 */
#define I2C_ID_NAME "tps65132"
#define TPS_ADDR 0x3E

#if defined(CONFIG_MTK_LEGACY)
static struct i2c_board_info tps65132_board_info __initdata = { I2C_BOARD_INFO(I2C_ID_NAME, TPS_ADDR) };
#endif
#if !defined(CONFIG_MTK_LEGACY)
static const struct of_device_id lcm_of_match[] = {
		{.compatible = "mediatek,I2C_LCD_BIAS"},
		{},
};
#endif

/*static struct i2c_client *tps65132_i2c_client;*/
static struct i2c_client *tps65132_i2c_client;

/*****************************************************************************
 * Function Prototype
 *****************************************************************************/
static int tps65132_probe(struct i2c_client *client, const struct i2c_device_id *id);
static int tps65132_remove(struct i2c_client *client);
/*****************************************************************************
 * Data Structure
 *****************************************************************************/

struct tps65132_dev {
	struct i2c_client *client;

};

static const struct i2c_device_id tps65132_id[] = {
	{I2C_ID_NAME, 0},
	{}
};

/* #if (LINUX_VERSION_CODE < KERNEL_VERSION(2,6,36)) */
/* static struct i2c_client_address_data addr_data = { .forces = forces,}; */
/* #endif */
static struct i2c_driver tps65132_iic_driver = {
	.id_table = tps65132_id,
	.probe = tps65132_probe,
	.remove = tps65132_remove,
	/* .detect			   = mt6605_detect, */
	.driver = {
		   .owner = THIS_MODULE,
		   .name = "tps65132",
#if !defined(CONFIG_MTK_LEGACY)
			.of_match_table = lcm_of_match,
#endif
		   },
};

static int tps65132_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	LCM_LOGI("tps65132_iic_probe\n");
	LCM_LOGI("TPS: info==>name=%s addr=0x%x\n", client->name, client->addr);
	tps65132_i2c_client = client;
	return 0;
}

static int tps65132_remove(struct i2c_client *client)
{
	LCM_LOGI("tps65132_remove\n");
	tps65132_i2c_client = NULL;
	i2c_unregister_device(client);
	return 0;
}

/*static int tps65132_write_bytes(unsigned char addr, unsigned char value)*/
#if !defined(CONFIG_ARCH_MT6797)
static int tps65132_write_bytes(unsigned char addr, unsigned char value)
{
	int ret = 0;
	struct i2c_client *client = tps65132_i2c_client;
	char write_data[2] = { 0 };
	write_data[0] = addr;
	write_data[1] = value;
	ret = i2c_master_send(client, write_data, 2);
	if (ret < 0)
		LCM_LOGI("tps65132 write data fail !!\n");
	return ret;
}
#endif

static int __init tps65132_iic_init(void)
{
	LCM_LOGI("tps65132_iic_init\n");
#if defined(CONFIG_MTK_LEGACY)
	i2c_register_board_info(TPS_I2C_BUSNUM, &tps65132_board_info, 1);
#endif
	LCM_LOGI("tps65132_iic_init2\n");
	if(i2c_add_driver(&tps65132_iic_driver) != 0){
	LCM_LOGI("tps65132_iic_init failed\n");
	}
	LCM_LOGI("tps65132_iic_init success\n");
	return 0;
}

static void __exit tps65132_iic_exit(void)
{
	LCM_LOGI("tps65132_iic_exit\n");
	i2c_del_driver(&tps65132_iic_driver);
}


module_init(tps65132_iic_init);
module_exit(tps65132_iic_exit);

MODULE_AUTHOR("Mike Liu");
MODULE_DESCRIPTION("MTK TPS65132 I2C Driver");
MODULE_LICENSE("GPL");
#endif
#endif

/* static unsigned char lcd_id_pins_value = 0xFF; */
static const unsigned char LCD_MODULE_ID = 0x01;
#define LCM_DSI_CMD_MODE		0
#define FRAME_WIDTH 			(720)
#define FRAME_HEIGHT			(1440)

#define LCM_PHYSICAL_WIDTH		(64800)
#define LCM_PHYSICAL_HEIGHT		(115200)


#define set_gpio_lcd_enp(cmd) lcm_util.set_gpio_lcd_enp_bias(cmd)
#define set_gpio_lcd_enn(cmd) lcm_util.set_gpio_lcd_enn_bias(cmd)


#define REGFLAG_DELAY		0xFFFC
#define REGFLAG_UDELAY	0xFFFB
#define REGFLAG_END_OF_TABLE	0xFFFD
#define REGFLAG_RESET_LOW	0xFFFE
#define REGFLAG_RESET_HIGH	0xFFFF

//static LCM_DSI_MODE_SWITCH_CMD lcm_switch_mode_cmd;

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

struct LCM_setting_table {
	unsigned int cmd;
	unsigned char count;
	unsigned char para_list[64];
};

static struct LCM_setting_table lcm_suspend_setting[] = {

	{0x28, 0, {} },
	{REGFLAG_DELAY, 50, {} },
	{0x10, 0, {} },
	{REGFLAG_DELAY, 120, {} },
};

static struct LCM_setting_table init_setting[] = {
	{0xb9,3,{0x83,0x10,0x2b}},
	{0xb1,13,{0x04,0x2a,0x2b,0x2b,0x33,0x7a,0x02,0x83,0x03,0xaf,0x43,0xcc,0x33}},
	{0xd2,2,{0x2b,0x2b}},
	{0xb2,14,{0x00,0x00,0x78,0x00,0x10,0xc8,0x7e,0x00,0x00,0x00,0x00,0x14,0x68,0xd7}},
	{0xb4,14,{0x12,0x63,0x12,0x63,0x12,0x63,0x12,0x63,0x03,0xff,0x01,0x20,0x00,0xff}},
	{0xcc,1,{0x02}},
	{0xd3,39,{0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x00,0x08,0x00,0x37,0x00,0x33,0x37,0x0b,0x0b,0x00,0x00,0x32,0x10,0x09,0x00,0x09,0x32,0x10,0x07,0x00,0x07,0x32,0x10,0x08,0x00,0x00,0x00,0x00,0x00,0x00}},
	{0xd5,44,{0x18,0x18,0x18,0x18,0x18,0x18,0x22,0x23,0x20,0x21,0x04,0x05,0x06,0x07,0x00,0x01,0x02,0x03,0x18,0x18,0x19,0x19,0x19,0x19,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18}},
	{0xd6,44,{0x18,0x18,0x18,0x18,0x19,0x19,0x21,0x20,0x23,0x22,0x03,0x02,0x01,0x00,0x07,0x06,0x05,0x04,0x18,0x18,0x19,0x19,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18}},
	{0xe7,27,{0x14,0x14,0x12,0x82,0x10,0x82,0x00,0x00,0x00,0x00,0x00,0x00,0xff,0x0f,0x14,0x14,0x32,0xb9,0x23,0xb9,0x00,0x00,0x28,0x00,0x00,0x00,0x07}},
	{0xbd,1,{0x01}},
	{0xe7,9,{0x01,0x07,0x40,0x01,0x40,0x13,0x44,0x14,0x01}},
	{0xbd,1,{0x00}},
	{0xc1,1,{0x01}},
	{0xbd,1,{0x01}},
	{0xc1,57,{0x00,0x0c,0x1a,0x23,0x2c,0x33,0x3b,0x46,0x4b,0x50,0x54,0x58,0x5c,0x60,0x63,0x66,0x69,0x6c,0x6f,0x74,0x7a,0x7e,0x83,0x88,0x8d,0x91,0x96,0x9b,0xa0,0xa5,0xaa,0xaf,0xb5,0xbb,0xc2,0xc8,0xd0,0xd7,0xe0,0xec,0xf1,0xf4,0xf8,0xfb,0xfb,0x37,0x77,0xff,0x8b,0xba,0x17,0x39,0x57,0xe3,0x7c,0xb2,0x00}},
	{0xbd,1,{0x02}},
	{0xc1,57,{0x00,0x0b,0x18,0x22,0x2a,0x31,0x38,0x44,0x49,0x4d,0x51,0x55,0x59,0x5d,0x60,0x63,0x66,0x69,0x6c,0x71,0x76,0x7a,0x7f,0x84,0x89,0x8d,0x92,0x96,0x9b,0xa0,0xa4,0xa9,0xaf,0xb4,0xba,0xc0,0xc7,0xce,0xd6,0xde,0xe3,0xe6,0xe8,0xeb,0xeb,0x18,0x1d,0x3f,0x8b,0xa4,0xbb,0x62,0x0f,0x3b,0x52,0xde,0x00}},
	{0xbd,1,{0x03}},
	{0xc1,57,{0x00,0x0a,0x15,0x1e,0x25,0x2c,0x35,0x41,0x46,0x4c,0x50,0x54,0x57,0x5b,0x5e,0x61,0x64,0x68,0x6a,0x6f,0x74,0x78,0x7d,0x82,0x86,0x8b,0x8f,0x93,0x97,0x9c,0xa0,0xa5,0xaa,0xaf,0xb4,0xba,0xc0,0xc6,0xcd,0xd4,0xd8,0xda,0xdc,0xde,0xdd,0x11,0x93,0xc0,0xdf,0xc8,0xb5,0x86,0xde,0x5d,0x52,0xa6,0xc0}},
	{0xbd,1,{0x00}},
	{0xe3,13,{0x01,0x55,0x55,0x55,0x55,0xaa,0xaa,0xaa,0xaa,0x55,0x55,0x55,0x55}},
	{0xbd,1,{0x01}},
	{0xe3,57,{0x00,0x0c,0x1a,0x23,0x2c,0x33,0x3b,0x46,0x4b,0x50,0x54,0x58,0x5c,0x60,0x63,0x66,0x69,0x6c,0x6f,0x74,0x7a,0x7e,0x83,0x88,0x8d,0x91,0x96,0x9b,0xa0,0xa5,0xaa,0xaf,0xb5,0xbb,0xc2,0xc8,0xd0,0xd7,0xe0,0xec,0xf1,0xf4,0xf8,0xfb,0xff,0x37,0x77,0xff,0x8b,0xba,0x17,0x39,0x57,0xe3,0x7c,0xb2,0x00}},
	{0xbd,1,{0x02}},
	{0xe3,57,{0x00,0x0b,0x18,0x22,0x2a,0x31,0x38,0x44,0x49,0x4d,0x51,0x55,0x59,0x5d,0x60,0x63,0x66,0x69,0x6c,0x71,0x76,0x7a,0x7f,0x84,0x89,0x8d,0x92,0x96,0x9b,0xa0,0xa4,0xa9,0xaf,0xb4,0xba,0xc0,0xc7,0xce,0xd6,0xde,0xe3,0xe6,0xe8,0xeb,0xef,0x18,0x1d,0x3f,0x8b,0xa4,0xbb,0x62,0x0f,0x3b,0x52,0xde,0x00}},
	{0xbd,1,{0x03}},
	{0xe3,57,{0x00,0x0a,0x15,0x1e,0x25,0x2c,0x35,0x41,0x46,0x4c,0x50,0x54,0x57,0x5b,0x5e,0x61,0x64,0x68,0x6a,0x6f,0x74,0x78,0x7d,0x82,0x86,0x8b,0x8f,0x93,0x97,0x9c,0xa0,0xa5,0xaa,0xaf,0xb4,0xba,0xc0,0xc6,0xcd,0xd4,0xd8,0xda,0xdc,0xde,0xe1,0x11,0x93,0xc0,0xdf,0xc8,0xb5,0x86,0xde,0x5d,0x52,0xa6,0xc0}},
	{0xbd,1,{0x00}},
	{0xc0,4,{0x33,0x33,0x00,0xb3}},
	{0xbf,7,{0x00,0x00,0x00,0x04,0x97,0xf7,0x80}},
	{0xc7,10,{0x00,0xc2,0x30,0x02,0x42,0x00,0x00,0x00,0x00,0x08}},
	{0xce,1,{0x05}},
	{0xe5,13,{0x06,0x20,0x18,0x08,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x18}},
	{0xe6,60,{0xc0,0xc0,0x00,0x00,0xa5,0xc0,0xc0,0x00,0x00,0xa5,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa,0x00,0x00,0x00,0x00,0xaa}},
	/* sleep out */
	{0x11, 0, {} },
	{REGFLAG_DELAY, 120, {} },
	/* display on */
	{0x29, 0, {} },
	{REGFLAG_DELAY, 20, {} },
	{REGFLAG_END_OF_TABLE, 0x00, {} }
};

#ifdef CONFIG_LCT_CABC_MODE_SUPPORT

#define  CABC_MODE_SETTING_DIS 0
#define  CABC_MODE_SETTING_UI 1
#define  CABC_MODE_SETTING_STILL 2
#define  CABC_MODE_SETTING_MV  3

static struct LCM_setting_table lcm_setting_dis[] = {
	{0x55,1,{0x00}},
	{REGFLAG_DELAY, 5, {}},
	{0x53,1,{0x24}},
	{REGFLAG_END_OF_TABLE, 0x00, {}}
};

static struct LCM_setting_table lcm_setting_ui[] = {
	{0x55,1,{0x01}},
	{REGFLAG_DELAY, 5, {}},
	{0x53,1,{0x24}},
	{REGFLAG_END_OF_TABLE, 0x00, {}}
};

static struct LCM_setting_table lcm_setting_still[] = {
	{0x55,1,{0x02}},
	{REGFLAG_DELAY, 5, {}},
	{0x53,1,{0x24}},
	{REGFLAG_END_OF_TABLE, 0x00, {}}
};

static struct LCM_setting_table lcm_setting_mv[] = {
	{0x55,1,{0x03}},
		{REGFLAG_DELAY, 5, {}},
	{0x53,1,{0x2c}},
	{REGFLAG_END_OF_TABLE, 0x00, {}}
};

unsigned char cabc_mode = 0x01;
#define  INIT_SETTING_CABC_INDEX 25

static void push_table_v22(void *handle, struct LCM_setting_table *table, unsigned int count,
			   unsigned char force_update)
{
	unsigned int i;
	for (i = 0; i < count; i++) {

		unsigned cmd;
		void *cmdq = handle;
		cmd = table[i].cmd;

		switch (cmd) {

		case REGFLAG_DELAY:
			MDELAY(table[i].count);
			break;

		case REGFLAG_END_OF_TABLE:
			break;

		default:
			dsi_set_cmdq_V22(cmdq, cmd, table[i].count, table[i].para_list, force_update);
		}
	}

}

static void lcm_cabc_cmdq(void *handle, unsigned int mode)
{
	cabc_mode = mode;
	switch(mode){
		case CABC_MODE_SETTING_DIS:
			push_table_v22(handle,lcm_setting_dis, sizeof(lcm_setting_dis) /sizeof(struct LCM_setting_table), 1);
				break;
		case CABC_MODE_SETTING_UI:
			push_table_v22(handle,lcm_setting_ui, sizeof(lcm_setting_ui) /sizeof(struct LCM_setting_table), 1);
				 break;
		case CABC_MODE_SETTING_STILL:
			 push_table_v22(handle,lcm_setting_still, sizeof(lcm_setting_still) /sizeof(struct LCM_setting_table), 1);
			break;
		case CABC_MODE_SETTING_MV:
			 push_table_v22(handle,lcm_setting_mv, sizeof(lcm_setting_mv) /sizeof(struct LCM_setting_table), 1);
				 break;
		default:
			 push_table_v22(handle,lcm_setting_ui, sizeof(lcm_setting_ui) /sizeof(struct LCM_setting_table), 1);
	}
}
#endif

static struct LCM_setting_table bl_level[] = {
	{0x51, 1, {0xFF} },
	{REGFLAG_END_OF_TABLE, 0x00, {} }
};

static void push_table(void *cmdq, struct LCM_setting_table *table,
	unsigned int count, unsigned char force_update)
{
	unsigned int i;
	unsigned cmd;

	for (i = 0; i < count; i++) {
		cmd = table[i].cmd;

		switch (cmd) {

		case REGFLAG_DELAY:
			if (table[i].count <= 10)
				MDELAY(table[i].count);
			else
				MDELAY(table[i].count);
			break;

		case REGFLAG_UDELAY:
			UDELAY(table[i].count);
			break;

		case REGFLAG_END_OF_TABLE:
			break;

		default:
			dsi_set_cmdq_V22(cmdq, cmd, table[i].count, table[i].para_list, force_update);
		}
	}
}


static void lcm_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(LCM_UTIL_FUNCS));
}


static void lcm_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(LCM_PARAMS));

	params->type = LCM_TYPE_DSI;

	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;

	params->physical_width = LCM_PHYSICAL_WIDTH/1000;
	params->physical_height = LCM_PHYSICAL_HEIGHT/1000;
	params->physical_width_um = LCM_PHYSICAL_WIDTH;
	params->physical_height_um = LCM_PHYSICAL_HEIGHT;

#if (LCM_DSI_CMD_MODE)
	params->dsi.mode = CMD_MODE;
	params->dsi.switch_mode = SYNC_PULSE_VDO_MODE;
	lcm_dsi_mode = CMD_MODE;
#else
	params->dsi.mode = SYNC_PULSE_VDO_MODE;
	//params->dsi.switch_mode = CMD_MODE;
	//lcm_dsi_mode = SYNC_PULSE_VDO_MODE;
#endif
	LCM_LOGI("lcm_get_params lcm_dsi_mode %d\n", lcm_dsi_mode);
	params->dsi.switch_mode_enable = 0;

	/* DSI */
	/* Command mode setting */
	params->dsi.LANE_NUM = LCM_THREE_LANE;
	/* The following defined the fomat for data coming from LCD engine. */
	params->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
	params->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
	params->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;

	/* Highly depends on LCD driver capability. */
	params->dsi.packet_size = 256;
	/* video mode timing */

	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	params->dsi.vertical_sync_active = 2;
	params->dsi.vertical_backporch = 15;
	params->dsi.vertical_frontporch = 255;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 12;
	params->dsi.horizontal_backporch = 12;
	params->dsi.horizontal_frontporch = 12;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;
	params->dsi.ssc_disable = 0;
#ifndef CONFIG_FPGA_EARLY_PORTING
#if (LCM_DSI_CMD_MODE)
	params->dsi.PLL_CLOCK = 420;	/* this value must be in MTK suggested table */
#else
	params->dsi.PLL_CLOCK = 336;	/* this value must be in MTK suggested table */
#endif
	//params->dsi.PLL_CK_CMD = 420;
	//params->dsi.PLL_CK_VDO = 440;
#else
	params->dsi.pll_div1 = 0;
	params->dsi.pll_div2 = 0;
	params->dsi.fbk_div = 0x1;
#endif
	//params->dsi.CLK_HS_POST = 36;
	params->dsi.clk_lp_per_line_enable = 0;

		params->dsi.esd_check_enable = 1;
		params->dsi.customization_esd_check_enable = 0;

		params->dsi.lcm_esd_check_table[0].cmd			 = 0xD9;
		params->dsi.lcm_esd_check_table[0].count		= 1;
		params->dsi.lcm_esd_check_table[0].para_list[0] = 0x80;

		params->dsi.lcm_esd_check_table[1].cmd		 = 0x09;
		params->dsi.lcm_esd_check_table[1].count		 = 3;
		params->dsi.lcm_esd_check_table[1].para_list[0] = 0x80;
		params->dsi.lcm_esd_check_table[1].para_list[1] = 0x73;
		params->dsi.lcm_esd_check_table[1].para_list[2] = 0x06;

	params->dsi.HS_TRAIL = 5;

}

#ifdef BUILD_LK
#ifndef CONFIG_FPGA_EARLY_PORTING
#define TPS65132_SLAVE_ADDR_WRITE  0x7C
static struct mt_i2c_t TPS65132_i2c;

static int TPS65132_write_byte(kal_uint8 addr, kal_uint8 value)
{
	kal_uint32 ret_code = I2C_OK;
	kal_uint8 write_data[2];
	kal_uint16 len;

	write_data[0] = addr;
	write_data[1] = value;

	TPS65132_i2c.id = I2C_I2C_LCD_BIAS_CHANNEL;	/* I2C2; */
	/* Since i2c will left shift 1 bit, we need to set FAN5405 I2C address to >>1 */
	TPS65132_i2c.addr = (TPS65132_SLAVE_ADDR_WRITE >> 1);
	TPS65132_i2c.mode = ST_MODE;
	TPS65132_i2c.speed = 100;
	len = 2;

	ret_code = i2c_write(&TPS65132_i2c, write_data, len);
	/* printf("%s: i2c_write: ret_code: %d\n", __func__, ret_code); */

	return ret_code;
}

#else


#endif
#endif




static void lcm_init(void)
{
	unsigned char cmd = 0x0;
	unsigned char data = 0xFF;
	int ret = 0;
	cmd = 0x00;
	data = 0x0E;

	SET_RESET_PIN(0);
	set_gpio_lcd_enp(1);
	MDELAY(5);
	set_gpio_lcd_enn(1);
	MDELAY(5);
#ifdef BUILD_LK
	ret = TPS65132_write_byte(cmd, data);
#else
#if !defined(CONFIG_ARCH_MT6797)
	ret = tps65132_write_bytes(cmd, data);
#endif
#endif

	if (ret < 0)
		LCM_LOGI("hx83102b----tps6132----cmd=%0x--i2c write error----\n", cmd);
	else
		LCM_LOGI("hx83102b----tps6132----cmd=%0x--i2c write success----\n", cmd);

	cmd = 0x01;
	data = 0x0E;

#ifdef BUILD_LK
	ret = TPS65132_write_byte(cmd, data);
#else
#if !defined(CONFIG_ARCH_MT6797)
	ret = tps65132_write_bytes(cmd, data);
#endif
#endif

	if (ret < 0)
		LCM_LOGI("hx83102b----tps6132----cmd=%0x--i2c write error----\n", cmd);
	else
		LCM_LOGI("hx83102b----tps6132----cmd=%0x--i2c write success----\n", cmd);
	SET_RESET_PIN(1);
	MDELAY(5);
	SET_RESET_PIN(0);
	MDELAY(5);

	SET_RESET_PIN(1);
	MDELAY(10);
	push_table(NULL, init_setting, sizeof(init_setting) / sizeof(struct LCM_setting_table), 1);
		LCM_LOGI("hx83102b----tps6132----lcm mode = vdo mode :%d----\n", lcm_dsi_mode);

}

#ifdef CONFIG_LCDKIT_DRIVER
#include "lcdkit_fb_util.h"
#endif

static void lcm_suspend(void)
{
	push_table(NULL, lcm_suspend_setting, sizeof(lcm_suspend_setting) / sizeof(struct LCM_setting_table), 1);
	//MDELAY(10);
	set_gpio_lcd_enn(0);
	set_gpio_lcd_enp(0);

	/* SET_RESET_PIN(0); */
}

static void lcm_resume(void)
{
	lcm_init();
}

#if 0
static unsigned int lcm_compare_id(void)
{
	unsigned int id = 0;
	unsigned char buffer[2];
	unsigned int array[16];

	SET_RESET_PIN(1);
	SET_RESET_PIN(0);
	MDELAY(1);

	SET_RESET_PIN(1);
	MDELAY(20);

	array[0] = 0x00023700;	/* read id return two byte,version and id */
	dsi_set_cmdq(array, 1, 1);

	read_reg_v2(0xF4, buffer, 2);
	id = buffer[0];		/* we only need ID */

	LCM_LOGI("%s,nt35695 debug: nt35695 id = 0x%08x\n", __func__, id);

	if (id == LCM_ID_NT35695)
		return 1;
	else
		return 0;

}
#endif

#if 0
#define LCDKIT_REG_CHECK_NUM	5
static ssize_t lcdkit_check_reg_show(void* pdata, char* buf)
{
	int ret = 0;
	char expect_ptr[3] = {0x80,0x73,0x06};
	unsigned int count;
	unsigned char value[3];

	for (count = 0; count < LCDKIT_REG_CHECK_NUM; count++)
	{
		ret = 0;
		 lcdkit_dsi_rx_block_data(0x09,value,3);

		if((value[0] != expect_ptr[0]) || (value[1] != expect_ptr[1]) || (value[2] != expect_ptr[2]))
		{
			ret = 1;
			LCM_LOGI("%s value[0]=0x%0x,value[1]=0x%0x,value[2]=0x%0x\n",__func__,value[0],value[1],value[2]);
			LCM_LOGI("%s expect_ptr[0]=0x%0x,expect_ptr[1]=0x%0x,expect_ptr=0x%0x\n",__func__,expect_ptr[0],expect_ptr[1],expect_ptr[2]);
			continue;
		}
			LCM_LOGI("%s value[0]=0x%0x,value[1]=0x%0x,value[2]=0x%0x\n",__func__,value[0],value[1],value[2]);
			LCM_LOGI("%s expect_ptr[0]=0x%0x,expect_ptr[1]=0x%0x,expect_ptr=0x%0x\n",__func__,expect_ptr[0],expect_ptr[1],expect_ptr[2]);
		if (0 == ret)
		{
			break;
		}
	}

	if (0 == ret)
	{
		ret = snprintf(buf, PAGE_SIZE, "OK\n");
	}
	else
	{
		ret = snprintf(buf, PAGE_SIZE, "ERROR\n");
	}
	return ret;
}
#endif

#ifdef LCT_LCM_ATA_TEST
#ifndef BUILD_LK
extern atomic_t ESDCheck_byCPU;
#endif

static unsigned int lcm_ata_check(unsigned char *buffer)
{
#ifndef BUILD_LK
	unsigned int ret = 0 ,ret1=2;
	unsigned char x0_MSB = 0x4;//((x0>>8)&0xFF);
	unsigned char x0_LSB = 0x1;//(x0&0xFF);
	unsigned char x1_MSB = 0x3;//((x1>>8)&0xFF);
	unsigned char x1_LSB = 0x5;//(x1&0xFF);

	unsigned int data_array[3];
	unsigned char read_buf[4];

	#ifdef BUILD_LK
	printf("ATA check size = 0x%x,0x%x,0x%x,0x%x in lk\n",x0_MSB,x0_LSB,x1_MSB,x1_LSB);
	#else
	printk("ATA check size = 0x%x,0x%x,0x%x,0x%x in ker\n",x0_MSB,x0_LSB,x1_MSB,x1_LSB);
	#endif


	data_array[0]= 0x0005390A;//HS packet
	data_array[1]= (x1_MSB<<24)|(x0_LSB<<16)|(x0_MSB<<8)|0xe0;
	data_array[2]= (x1_LSB);
	dsi_set_cmdq(data_array, 3, 1);

	//data_array[0] = 0x00043700;
	data_array[0] = 0x00013700; //modify by panfei
	dsi_set_cmdq(data_array, 1, 1);

	atomic_set(&ESDCheck_byCPU, 1);
	//read_reg_v2(0xe0, read_buf, 4);
	read_reg_v2(0xdc, read_buf, 1);
	atomic_set(&ESDCheck_byCPU, 0);

	//if((read_buf[0] == x0_MSB) && (read_buf[1] == x0_LSB)&& (read_buf[2] == x1_MSB) && (read_buf[3] == x1_LSB))
	//if((read_buf[0] == x0_MSB) && (read_buf[1] == x0_LSB))
	if(read_buf[0] == 0x0f)
		ret = 1;
	else
		ret = 0;
	#ifdef BUILD_LK
	printf("ATA read buf size = 0x%x,0x%x,0x%x,0x%x,ret= %d in lk\n",read_buf[0],read_buf[1],read_buf[2],read_buf[3],ret);
	#else
	printk("ATA read buf size = 0x%x,0x%x,0x%x,0x%x,ret= %d ret1= %d in ker\n",read_buf[0],read_buf[1],read_buf[2],read_buf[3],ret,ret1);
	#endif

	return ret;
#endif
}
#endif

static void lcm_setbacklight_cmdq(void *handle, unsigned int level)
{
	LCM_LOGI("%s,hx83102b backlight: level = %d\n", __func__, level);
	bl_level[0].para_list[0] = level;

	push_table(handle, bl_level, sizeof(bl_level) / sizeof(struct LCM_setting_table), 1);
}



/* M6 panel-diagnostic hooks referenced by primary_display.c.
 * They poke ILI9881 page registers and are meaningless for HX83102B,
 * so provide no-op stubs to satisfy the external references. */
void lcm_m6_diag_read_stock_pages(void) { }
void lcm_m6_diag_page5_2a_probe(unsigned int value, unsigned int hold_ms) { }
void lcm_m6_diag_mode_ctrl_probe(unsigned int value, unsigned int hold_ms) { }

LCM_DRIVER hx83102b_hd_dsi_vdo_lide_lcm_drv = {
	.name = "hx83102b_hd_dsi_vdo_lide",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
	//.compare_id = lcm_compare_id,
#ifdef LCT_LCM_ATA_TEST
	.ata_check = lcm_ata_check,
#endif
	.set_backlight_cmdq = lcm_setbacklight_cmdq,

#ifdef CONFIG_LCT_CABC_MODE_SUPPORT
	.set_cabc_cmdq = lcm_cabc_cmdq,
#endif

};
