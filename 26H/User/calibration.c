/**
 * @file    calibration.c
 * @brief   Visual-physical coordinate 3-point calibration module
 * @note    Uses STM32F4 internal Flash for storage (Sector 7)
 */

#include "calibration.h"
#include "k230_uart.h"
#include "key.h"
#include <string.h>

/* ========================== Global =================================== */
CalibrationData g_cal_data;

/* ========================== Internal State =========================== */
static CalStep g_cal_step = CAL_STEP_IDLE;
static uint8_t g_cal_active = 0;
static uint8_t g_sample_cnt = 0;
static uint32_t g_sample_sum = 0;
static float g_results[3] = {0};
static uint32_t g_last_sample_tick = 0;

/* ========================== Flash Ops ================================ */

static void Calibration_FlashLoad(void)
{
    CalibrationData *pFlash = (CalibrationData *)CAL_FLASH_ADDR;
    if (pFlash->magic == 0xCA11B8A0)
    {
        g_cal_data = *pFlash;
    }
    else
    {
        memset(&g_cal_data, 0, sizeof(CalibrationData));
    }
}

static uint8_t Calibration_FlashSave(void)
{
    HAL_StatusTypeDef status;
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase_cfg;
    erase_cfg.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_cfg.Sector = FLASH_SECTOR_7;
    erase_cfg.NbSectors = 1;
    erase_cfg.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t sector_error = 0;
    status = HAL_FLASHEx_Erase(&erase_cfg, &sector_error);
    if (status != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0;
    }
    g_cal_data.magic = 0xCA11B8A0;
    uint32_t *src = (uint32_t *)&g_cal_data;
    uint32_t addr = CAL_FLASH_ADDR;
    for (uint32_t i = 0; i < (sizeof(CalibrationData) + 3) / 4; i++)
    {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint64_t)src[i]);
        if (status != HAL_OK)
        {
            HAL_FLASH_Lock();
            return 0;
        }
        addr += 4;
    }
    HAL_FLASH_Lock();
    return 1;
}

/* ========================== Init ===================================== */

void Calibration_Init(void)
{
    Calibration_FlashLoad();
    /* Upgrade only this car's known old triplet in RAM, never erase sector 7. */
    if (g_cal_data.magic == CAL_MAGIC && g_cal_data.n0 == 411.2666626f &&
        g_cal_data.n1 == 562.4666748f && g_cal_data.n2 == 271.2666626f) {
        g_cal_data.n0 = 419.0365f;
        g_cal_data.n1 = 567.0152f;
        g_cal_data.n2 = 267.6749f;
    }
    g_cal_step = CAL_STEP_IDLE;
    g_cal_active = 0;
    g_sample_cnt = 0;
    g_sample_sum = 0;
    memset(g_results, 0, sizeof(g_results));
}

/* ========================== Flow ===================================== */

void Calibration_Enter(void)
{
    g_cal_active = 1;
    g_cal_step = CAL_STEP_CENTER;
    g_sample_cnt = 0;
    g_sample_sum = 0;
    memset(g_results, 0, sizeof(g_results));
    g_last_sample_tick = 0;
}

static uint8_t Calibration_SampleOnce(void)
{
    static uint32_t last_seq;
    K230TrackData f = K230_Snapshot();
    if (f.seq == last_seq || f.x > 800 || HAL_GetTick() - f.stamp >= 100) return 0;
    last_seq = f.seq;
    uint16_t x = f.x;
    g_sample_sum += x;
    g_sample_cnt++;
    return 1;
}

static void Calibration_FinishStep(void)
{
    float avg = 0.0f;
    if (g_sample_cnt > 0)
        avg = (float)g_sample_sum / (float)g_sample_cnt;
    switch (g_cal_step)
    {
    case CAL_STEP_CENTER:
        g_results[0] = avg;
        g_cal_step = CAL_STEP_PLUS;
        break;
    case CAL_STEP_PLUS:
        g_results[1] = avg;
        g_cal_step = CAL_STEP_MINUS;
        break;
    case CAL_STEP_MINUS:
        g_results[2] = avg;
        g_cal_step = CAL_STEP_RESULT;
        break;
    default:
        break;
    }
    g_sample_cnt = 0;
    g_sample_sum = 0;
}

uint8_t Calibration_Process(uint8_t key_event, uint8_t key_l_event)
{
    if (!g_cal_active)
        return 0;
    uint32_t now = HAL_GetTick();
    if (key_l_event == KEY_EVENT_LONG && g_cal_step != CAL_STEP_RESULT)
    {
        g_cal_active = 0;
        return 2;
    }
    if (g_cal_step == CAL_STEP_CENTER || g_cal_step == CAL_STEP_PLUS || g_cal_step == CAL_STEP_MINUS)
    {
        if (key_event == KEY_EVENT_SHORT)
        {
            if (g_sample_cnt == 0)
            {
                g_sample_sum = 0;
                g_last_sample_tick = now;
                Calibration_SampleOnce(); /* 立即采集第一个样本, g_sample_cnt → 1 */
            }
        }
        if (g_sample_cnt > 0 && g_sample_cnt < 15)
        {
            if (now - g_last_sample_tick >= 30)
            {
                g_last_sample_tick = now;
                Calibration_SampleOnce();
            }
        }
        if (g_sample_cnt >= 15)
        {
            Calibration_FinishStep();
        }
    }
    if (g_cal_step == CAL_STEP_RESULT)
    {
        if (key_event == KEY_EVENT_SHORT)
        {
            CalibrationData old = g_cal_data;
            g_cal_data.n0 = g_results[0];
            g_cal_data.n1 = g_results[1];
            g_cal_data.n2 = g_results[2];
            g_cal_data.magic = CAL_MAGIC;
            if (!Calibration_IsValid() || !Calibration_FlashSave()) {
                g_cal_data = old;
                Calibration_Enter();
                return 0;
            }
            g_cal_active = 0;
            return 1;
        }
        if (key_event == KEY_EVENT_LONG)
        {
            g_cal_active = 0;
            return 2;
        }
    }
    return 0;
}

/* ========================== Queries ================================== */

CalStep Calibration_GetStep(void) { return g_cal_step; }
uint8_t Calibration_GetSampleProgress(void) { return g_sample_cnt; }

float Calibration_GetResult(uint8_t step_index)
{
    if (step_index < 3)
        return g_results[step_index];
    return 0.0f;
}

uint8_t Calibration_IsValid(void)
{
    float a = g_cal_data.n1, b = g_cal_data.n2, c = g_cal_data.n0;
    return g_cal_data.magic == CAL_MAGIC && a >= 0 && b >= 0 && a <= 800 && b <= 800 &&
           ((a > c + 5 && b < c - 5) || (b > c + 5 && a < c - 5));
}

/* New key-based calibrations use their own three points, not stale endpoints. */
static float map_axis(float value, int inverse)
{
    if (!Calibration_IsValid()) return 0;
    float p[] = {125.9562f,g_cal_data.n2,g_cal_data.n0,g_cal_data.n1,719.8635f};
    int five = p[1]==267.6749f && p[2]==419.0365f && p[3]==567.0152f;
    int i = five ? 0 : 1, last = five ? 3 : 2;
    while (i < last && (inverse ? value > (i-1)*5.f :
           (p[3]>p[1] ? value>p[i+1] : value<p[i+1]))) ++i;
    float cm=(i-2)*5.f, slope=(p[i+1]-p[i])*.2f;
    return inverse ? p[i]+(value-cm)*slope : cm+(value-p[i])/slope;
}
float Calibration_PixelToCm(float px) { return map_axis(px,0); }
float Calibration_CmToPixel(float cm) { return map_axis(cm,1); }
