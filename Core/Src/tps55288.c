/*
 * tps55288.c
 *
 *  Created on: Mar 17, 2026
 *      Author: kangc
 */
#include "main.h"
#include <string.h>
#include <stdbool.h>


extern I2C_HandleTypeDef hi2c2;

/* TPS55288 I2C address
 * 7-bit address is 0x74 or 0x75 depending on I2CADD pin.
 * HAL uses left-shifted 8-bit address.
 */
#define TPS55288_ADDR_74            (0x74U << 1)
#define TPS55288_ADDR_75            (0x75U << 1)

/* Register map */
#define TPS55288_REG_REF_LSB        0x00U
#define TPS55288_REG_REF_MSB        0x01U
#define TPS55288_REG_IOUT_LIMIT     0x02U
#define TPS55288_REG_VOUT_SR        0x03U
#define TPS55288_REG_VOUT_FS        0x04U
#define TPS55288_REG_CDC            0x05U
#define TPS55288_REG_MODE           0x06U
#define TPS55288_REG_STATUS         0x07U

/* STATUS bits */
#define TPS55288_STATUS_SCP         (1U << 7)
#define TPS55288_STATUS_OCP         (1U << 6)
#define TPS55288_STATUS_OVP         (1U << 5)

/* Register values for external FB */
#define TPS55288_REF_CODE_5V_EXT    0x01AFU  /* 431 decimal */
#define TPS55288_VOUT_FS_EXT_FB     0x80U    /* FB bit = 1, external feedback */
#define TPS55288_MODE_ENABLE        0xA1U    /* OE=1, HICCUP=1, MODE=1 */

/* Debug/startup values */
#define TPS55288_CDC_DEFAULT        0x00U
#define TPS55288_VOUT_SR_DEFAULT    0x01U
#define TPS55288_IOUT_LIMIT_DEFAULT 0xE4U    /* 50 mV current limit, default style */

typedef struct
{
  uint8_t i2c_addr;
  uint8_t ref_lsb;
  uint8_t ref_msb;
  uint8_t iout_limit;
  uint8_t vout_sr;
  uint8_t vout_fs;
  uint8_t cdc;
  uint8_t mode;
  uint8_t status;
  bool scp_active;
  bool ocp_active;
  bool ovp_active;
  uint8_t op_mode;
} TPS55288_Debug_t;

static uint16_t g_tps_addr = TPS55288_ADDR_74;
TPS55288_Debug_t g_tps_dbg;

static HAL_StatusTypeDef TPS55288_WriteReg(uint16_t dev_addr, uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c2,
                           dev_addr,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1,
                           100);
}

static HAL_StatusTypeDef TPS55288_ReadReg(uint16_t dev_addr, uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(&hi2c2,
                          dev_addr,
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          value,
                          1,
                          100);
}

static HAL_StatusTypeDef TPS55288_IsReady(uint16_t dev_addr)
{
  return HAL_I2C_IsDeviceReady(&hi2c2, dev_addr, 3, 100);
}

static HAL_StatusTypeDef TPS55288_AutoDetectAddress(void)
{
  if (TPS55288_IsReady(TPS55288_ADDR_74) == HAL_OK)
  {
    g_tps_addr = TPS55288_ADDR_74;
    return HAL_OK;
  }

  if (TPS55288_IsReady(TPS55288_ADDR_75) == HAL_OK)
  {
    g_tps_addr = TPS55288_ADDR_75;
    return HAL_OK;
  }

  return HAL_ERROR;
}

/* REF is a 10-bit code.
 * LSB must be written first, then MSB.
 * REF takes effect when register 0x01 is written.
 */
static HAL_StatusTypeDef TPS55288_SetRefCode(uint16_t ref_code)
{
  HAL_StatusTypeDef ret;
  uint8_t lsb = (uint8_t)(ref_code & 0xFFU);
  uint8_t msb = (uint8_t)((ref_code >> 8) & 0x03U);

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_REF_LSB, lsb);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_REF_MSB, msb);
  if (ret != HAL_OK)
  {
    return ret;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef TPS55288_ReadAll(TPS55288_Debug_t *dbg)
{
  HAL_StatusTypeDef ret;

  memset(dbg, 0, sizeof(*dbg));
  dbg->i2c_addr = (uint8_t)(g_tps_addr >> 1);

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_REF_LSB, &dbg->ref_lsb);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_REF_MSB, &dbg->ref_msb);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_IOUT_LIMIT, &dbg->iout_limit);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_VOUT_SR, &dbg->vout_sr);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_VOUT_FS, &dbg->vout_fs);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_CDC, &dbg->cdc);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_MODE, &dbg->mode);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_ReadReg(g_tps_addr, TPS55288_REG_STATUS, &dbg->status);
  if (ret != HAL_OK)
  {
    return ret;
  }

  dbg->scp_active = ((dbg->status & TPS55288_STATUS_SCP) != 0U);
  dbg->ocp_active = ((dbg->status & TPS55288_STATUS_OCP) != 0U);
  dbg->ovp_active = ((dbg->status & TPS55288_STATUS_OVP) != 0U);
  dbg->op_mode = (dbg->status & 0x03U);

  return HAL_OK;
}

/* External FB, 5.0 V target
 *
 * RFB_UP = 102k
 * RFB_BT = 11k
 * VREF = 5.0 * 11 / (102 + 11) = 0.4867 V
 * REF code = 0.4867 / 1.129mV ≈ 431 = 0x01AF
 */
HAL_StatusTypeDef TPS55288_Start5V_ExternalFB(void)
{
  HAL_StatusTypeDef ret;

  ret = TPS55288_AutoDetectAddress();
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* Optional default startup values */
  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_CDC, TPS55288_CDC_DEFAULT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_IOUT_LIMIT, TPS55288_IOUT_LIMIT_DEFAULT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_VOUT_SR, TPS55288_VOUT_SR_DEFAULT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* Select external feedback mode */
  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_VOUT_FS, TPS55288_VOUT_FS_EXT_FB);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* Program VREF for 5.0 V with 102k / 11k divider */
  ret = TPS55288_SetRefCode(TPS55288_REF_CODE_5V_EXT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* Enable output */
  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_MODE, TPS55288_MODE_ENABLE);
  if (ret != HAL_OK)
  {
    return ret;
  }

  HAL_Delay(10);

  return TPS55288_ReadAll(&g_tps_dbg);
}

/* Debug only:
 * Use this only for troubleshooting if OCP blocks startup.
 * This disables output current limit.
 */
HAL_StatusTypeDef TPS55288_Start5V_ExternalFB_NoOCP_Debug(void)
{
  HAL_StatusTypeDef ret;

  ret = TPS55288_AutoDetectAddress();
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_CDC, TPS55288_CDC_DEFAULT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* bit7 = 0: current limit disabled */
  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_IOUT_LIMIT, 0x00U);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_VOUT_SR, TPS55288_VOUT_SR_DEFAULT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_VOUT_FS, TPS55288_VOUT_FS_EXT_FB);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_SetRefCode(TPS55288_REF_CODE_5V_EXT);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = TPS55288_WriteReg(g_tps_addr, TPS55288_REG_MODE, TPS55288_MODE_ENABLE);
  if (ret != HAL_OK)
  {
    return ret;
  }

  HAL_Delay(10);

  return TPS55288_ReadAll(&g_tps_dbg);
}





