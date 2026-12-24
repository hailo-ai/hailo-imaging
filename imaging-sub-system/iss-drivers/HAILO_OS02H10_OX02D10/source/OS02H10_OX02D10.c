/****************************************************************************
 *
 * The MIT License (MIT)
 *
 * Copyright (c) 2014-2023 Vivante Corporation
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 ****************************************************************************/

#include <common/return_codes.h>
#include <ebase/builtins.h>
#include <ebase/types.h>
#include <common/misc.h>
#include <errno.h>
#include <fcntl.h>
#include <float.h>
#include <isi/isi.h>
#include <isi/isi_iss.h>
#include <isi/isi_priv.h>
#include <limits.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/videodev2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "OS02H10_OX02D10_priv.h"
#include "vvsensor.h"

CREATE_TRACER(OS02H10_INFO, "OS02H10: ", INFO, 1)
CREATE_TRACER(OS02H10_WARN, "OS02H10: ", WARNING, 1)
CREATE_TRACER(OS02H10_ERROR, "OS02H10: ", ERROR, 1)
CREATE_TRACER(OS02H10_DEBUG, "OS02H10: ", INFO, 1)

#define LOG_ERROR(...) TRACE(OS02H10_ERROR, __VA_ARGS__)

/*
 * I2C: 8-bit register addresses in pages selected by 0xfd. Every access is one
 * I2C_RDWR transfer that selects its page and ends on page 0, as the kernel
 * driver does: reset does not clear 0xfd and u-boot reads the chip ID on page 0
 * without selecting it. ISI register addresses are (page << 8) | register.
 */
#define OS02H10_REG_PAGE 0xfd
#define OS02H10_PAGE_SYS 0x00
#define OS02H10_PAGE_CIS 0x01
#define OS02H10_PAGE_HOME OS02H10_PAGE_SYS
#define OS02H10_ISI_ADDR_PAGE(addr) (((addr) >> 8) & 0x0f)
#define OS02H10_ISI_ADDR_REG(addr) ((addr) & 0xff)
#define OS02H10_MAX_MSGS 16
/* Sensor returns EREMOTEIO while in runtime_suspend; retry briefly
 * until power-on completes (~20ms). */
#define OS02H10_I2C_MAX_ATTEMPTS 3
#define OS02H10_I2C_RETRY_INTERVAL_US 10000

/* Page 1: exposure, gain and blanking latch at frame end on the next update write */
#define OS02H10_REG_UPDATE 0x01
#define OS02H10_UPDATE 0x01
#define OS02H10_REG_EXPOSURE 0x03 /* rows, 16 bit */
#define OS02H10_REG_VBLANK 0x05 /* rows, 16 bit: VTS = OS02H10_VTS_FIXED + vblank */
#define OS02H10_REG_TEST_PATTERN 0x0d
#define OS02H10_TEST_PATTERN_ENABLE 0x01
#define OS02H10_RPC_READ_END_EN 0x02 /* reset value, keep set */
#define OS02H10_REG_AGAIN 0x24 /* 4.4 */
#define OS02H10_REG_DGAIN_H 0xcf /* dgain[10:8] in bits [6:4], HDR short in [2:0] */
#define OS02H10_REG_DGAIN_L 0xcd /* dgain[7:0] */
#define OS02H10_REG_SCG 0x3e /* conversion gain, values as the kernel's HCG ctrl */
#define OS02H10_SCG_HCG 0x3c
#define OS02H10_SCG_LCG 0x30
#define OS02H10_SCG_HDR_HCG 0x34 /* HDR: the short exposure stays LCG */
#define OS02H10_HCG_FACTOR 4.81f
/* HDR short frame, same formats as the long one */
#define OS02H10_REG_EXPOSURE_SHORT 0x4c
#define OS02H10_REG_AGAIN_SHORT 0x45
#define OS02H10_REG_DGAIN_SHORT_L 0xce

/* Kernel driver mode: HTS 1244 SCLK cycles at 84 MHz, VTS 2250 for 30 fps */
#define OS02H10_SCLK_HZ 84000000
#define OS02H10_HTS 1244
#define OS02H10_VTS_30FPS 2250
#define OS02H10_VTS_FIXED 1125
#define OS02H10_VTS_MAX 0xffff
#define OS02H10_EXPOSURE_MARGIN 4 /* exposure <= VTS - 4 rows */
#define OS02H10_EXP_MIN_LINES 1
#define OS02H10_EXP_KERNEL_DEFAULT 1000 /* kernel EXPOSURE default */
#define OS02H10_HTS_TO_ONE_LINE_EXP_NS(hts) \
    (((unsigned long long)(hts) * 1000000000ULL) / OS02H10_SCLK_HZ)
#define OS02H10_ONE_LINE_EXP_TIME_NS OS02H10_HTS_TO_ONE_LINE_EXP_NS(OS02H10_HTS)

/*
 * HDR, 2-exposure staggered: a row holds both exposures (2 linear rows). The
 * kernel runs the fixed maximum short exposure mode: the short frame trails
 * the long one by short_exp_max = 60 rows, within the ISP's 63-row buffer. The
 * short exposure stays below it (1..59). The long one stays 4 + 59 rows below VTS.
 */
#define OS02H10_HDR_HTS (2 * OS02H10_HTS)
#define OS02H10_HDR_SHORT_EXP_MAX 60 /* kernel P1:0xd8/0xd9 */
#define OS02H10_EXP_SHORT_MAX (OS02H10_HDR_SHORT_EXP_MAX - 1)
#define OS02H10_EXP_SHORT_KERNEL_DEFAULT 32 /* kernel exposure_short default */

/* Checked by the kernel driver at probe (P0:0x02..0x05) */
#define OS02H10_CHIP_ID 0x53024810

/* ANALOGUE_GAIN 16..248 (1x..15.5x), DIGITAL_GAIN 64..2047 (1x..31.98x) */
#define OS02H10_AGAIN_ONE 16
#define OS02H10_AGAIN_MAX 248
#define OS02H10_DGAIN_ONE 64
#define OS02H10_DGAIN_MAX 2047
#define OS02H10_GAIN_ACCURACY OS02H10_DGAIN_ONE
#define OS02H10_MAX_GAIN \
    ((OS02H10_AGAIN_MAX * OS02H10_DGAIN_MAX) / OS02H10_AGAIN_ONE)
#define OS02H10_MIN_GAIN_STEP (1.0f / OS02H10_DGAIN_ONE)

#define OS02H10_IRIS_MIN_VAL 1
#define OS02H10_IRIS_MAX_VAL 1

#define OS02H10_RES_FHD_WIDTH 1920
#define OS02H10_RES_FHD_HEIGHT 1080

static FlickerModePeaksPerSec flickerPeaksPerSecMap[] = {
    { ISI_AE_ANTIBANDING_MODE_OFF, 0 },
    { ISI_AE_ANTIBANDING_MODE_50HZ, 100 },
    { ISI_AE_ANTIBANDING_MODE_60HZ, 120 },
    { ISI_AE_ANTIBANDING_MODE_AUTO, 100 }
};

/*****************************************************************************
 *Forward Declarations
*****************************************************************************/
RESULT OS02H10_IsiSetIrisIss(IsiSensorHandle_t handle, const float NewIris);

/*****************************************************************************
 *Sensor Info
*****************************************************************************/

static struct vvsensor_mode_s pos02h10_mode_info[] = {
    /* 1920x1080 @ 30fps, 12-bit, SDR */
    {
        .index = 0,
        .size = {
            .bounds_width = OS02H10_RES_FHD_WIDTH,
            .bounds_height = OS02H10_RES_FHD_HEIGHT,
            .top = 0,
            .left = 0,
            .width = OS02H10_RES_FHD_WIDTH,
            .height = OS02H10_RES_FHD_HEIGHT,
        },
        .fps = 30 * ISI_FPS_ACCURACY,
        .hdr_mode = SENSOR_MODE_LINEAR,
        .bit_width = 12,
        .bayer_pattern = BAYER_BGGR,
        .ae_info = {
            .one_line_exp_time_ns = OS02H10_ONE_LINE_EXP_TIME_NS,
            .min_integration_time = OS02H10_EXP_MIN_LINES,
            .integration_accuracy = 1,
            .max_gain = OS02H10_MAX_GAIN,
            .min_gain = OS02H10_GAIN_ACCURACY,
            .gain_accuracy = OS02H10_GAIN_ACCURACY,
            .cur_fps = 30,
            .max_integration_time = OS02H10_VTS_30FPS - OS02H10_EXPOSURE_MARGIN,
        }
    },
    /* 1920x1080 @ 30fps, 12-bit, 2-exposure staggered HDR, long on VC0, short on VC1 */
    {
        .index = 1,
        .size = {
            .bounds_width = OS02H10_RES_FHD_WIDTH,
            .bounds_height = OS02H10_RES_FHD_HEIGHT,
            .top = 0,
            .left = 0,
            .width = OS02H10_RES_FHD_WIDTH,
            .height = OS02H10_RES_FHD_HEIGHT,
        },
        .fps = 30 * ISI_FPS_ACCURACY,
        .hdr_mode = SENSOR_MODE_HDR_STITCH,
        .stitching_mode = SENSOR_STITCHING_L_AND_S,
        .bit_width = 12,
        .bayer_pattern = BAYER_BGGR,
        .ae_info = {
            .one_line_exp_time_ns = OS02H10_HTS_TO_ONE_LINE_EXP_NS(OS02H10_HDR_HTS),
            .min_integration_time = OS02H10_EXP_MIN_LINES,
            .integration_accuracy = 1,
            .max_gain = OS02H10_MAX_GAIN,
            .min_gain = OS02H10_GAIN_ACCURACY,
            .gain_accuracy = OS02H10_GAIN_ACCURACY,
            .cur_fps = 30,
            /* The 3A drives the short exposure */
            .max_integration_time = OS02H10_EXP_SHORT_MAX,
        }
    },
};

static RESULT OS02H10_IsiSetPowerIss(IsiSensorHandle_t handle, bool_t on)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static void OS02H10_Msg(OS02H10_Context_t *pOS02H10Ctx, struct i2c_msg *msg, uint8_t *buf,
                        uint8_t reg, uint8_t val)
{
    buf[0] = reg;
    buf[1] = val;
    msg->addr = pOS02H10Ctx->i2c_addr;
    msg->flags = 0;
    msg->len = 2;
    msg->buf = buf;
}

static RESULT OS02H10_Xfer(OS02H10_Context_t *pOS02H10Ctx, struct i2c_msg *msgs, uint32_t num)
{
    struct i2c_rdwr_ioctl_data ioctl_data = { .msgs = msgs, .nmsgs = num };
    int ret = 0;
    int attempt;

    for (attempt = 0; attempt < OS02H10_I2C_MAX_ATTEMPTS; attempt++) {
        ret = ioctl(pOS02H10Ctx->i2c_fd, I2C_RDWR, &ioctl_data);
        if (ret >= 0)
            break;
        if (errno != EREMOTEIO)
            break;
        usleep(OS02H10_I2C_RETRY_INTERVAL_US);
    }
    if (ret < 0) {
        TRACE(OS02H10_ERROR, "%s: I2C_RDWR ioctl failed, error %d (%s) after %d attempt(s)\n",
              __func__, errno, strerror(errno), attempt + 1);
        return RET_FAILURE;
    }
    if (attempt > 0) {
        TRACE(OS02H10_INFO, "%s: I2C_RDWR ioctl recovered after %d EREMOTEIO retries\n",
              __func__, attempt);
    }

    return RET_SUCCESS;
}

/* After a failed transfer the sensor may be left on another page */
static void OS02H10_RestoreHomePage(OS02H10_Context_t *pOS02H10Ctx)
{
    struct i2c_msg msg;
    uint8_t buf[2];

    OS02H10_Msg(pOS02H10Ctx, &msg, buf, OS02H10_REG_PAGE, OS02H10_PAGE_HOME);
    (void)OS02H10_Xfer(pOS02H10Ctx, &msg, 1);
}

static RESULT OS02H10_ReadReg(OS02H10_Context_t *pOS02H10Ctx, uint8_t page, uint8_t reg,
                              uint32_t *pValue)
{
    struct i2c_msg msgs[4];
    uint8_t sel[2], home[2], out[1];
    uint32_t num = 0;
    RESULT result;

    OS02H10_Msg(pOS02H10Ctx, &msgs[num++], sel, OS02H10_REG_PAGE, page);
    msgs[num].addr = pOS02H10Ctx->i2c_addr;
    msgs[num].flags = 0;
    msgs[num].len = 1;
    msgs[num++].buf = &reg;
    msgs[num].addr = pOS02H10Ctx->i2c_addr;
    msgs[num].flags = I2C_M_RD;
    msgs[num].len = 1;
    msgs[num++].buf = out;
    if (page != OS02H10_PAGE_HOME)
        OS02H10_Msg(pOS02H10Ctx, &msgs[num++], home, OS02H10_REG_PAGE, OS02H10_PAGE_HOME);

    result = OS02H10_Xfer(pOS02H10Ctx, msgs, num);
    if (result != RET_SUCCESS) {
        TRACE(OS02H10_ERROR, "%s: read of P%u:0x%02x failed\n", __func__, page, reg);
        OS02H10_RestoreHomePage(pOS02H10Ctx);
        return result;
    }

    *pValue = out[0];
    return RET_SUCCESS;
}

/* @count register/value pairs of @page in one transfer, so no frame latches part of them */
static RESULT OS02H10_WriteRegs(OS02H10_Context_t *pOS02H10Ctx, uint8_t page,
                                const uint8_t (*regs)[2], uint32_t count)
{
    struct i2c_msg msgs[OS02H10_MAX_MSGS];
    uint8_t bufs[OS02H10_MAX_MSGS][2];
    uint32_t num = 0;
    RESULT result;

    if (count + 2 > OS02H10_MAX_MSGS)
        return RET_OUTOFRANGE;

    OS02H10_Msg(pOS02H10Ctx, &msgs[num], bufs[num], OS02H10_REG_PAGE, page);
    num++;
    for (uint32_t i = 0; i < count; i++, num++)
        OS02H10_Msg(pOS02H10Ctx, &msgs[num], bufs[num], regs[i][0], regs[i][1]);
    if (page != OS02H10_PAGE_HOME) {
        OS02H10_Msg(pOS02H10Ctx, &msgs[num], bufs[num], OS02H10_REG_PAGE, OS02H10_PAGE_HOME);
        num++;
    }

    result = OS02H10_Xfer(pOS02H10Ctx, msgs, num);
    if (result != RET_SUCCESS)
        OS02H10_RestoreHomePage(pOS02H10Ctx);
    return result;
}

static RESULT OS02H10_IsiReadRegIss(IsiSensorHandle_t handle,
                                    const uint32_t Addr, uint32_t *pValue)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    if (pValue == NULL) {
        return (RET_NULL_POINTER);
    }

    return OS02H10_ReadReg(pOS02H10Ctx, OS02H10_ISI_ADDR_PAGE(Addr), OS02H10_ISI_ADDR_REG(Addr),
                           pValue);
}

static RESULT OS02H10_IsiWriteRegIss(IsiSensorHandle_t handle,
                                     const uint32_t Addr, const uint32_t Value)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    const uint8_t regs[1][2] = { { OS02H10_ISI_ADDR_REG(Addr), Value & 0xff } };

    if (pOS02H10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    return OS02H10_WriteRegs(pOS02H10Ctx, OS02H10_ISI_ADDR_PAGE(Addr), regs, 1);
}

static RESULT OS02H10_UpdateFps(OS02H10_Context_t *pOS02H10Ctx, uint32_t vts)
{
    float frame_time = vts * pOS02H10Ctx->one_line_exp_time;

    if (frame_time == 0)
        return RET_FAILURE;

    pOS02H10Ctx->CurrFps = (uint32_t)(roundf(1 / frame_time)) * ISI_FPS_ACCURACY;
    return RET_SUCCESS;
}

static void OS02H10_AddReg(uint8_t (*regs)[2], uint32_t *count, uint8_t reg, uint32_t val)
{
    regs[*count][0] = reg;
    regs[*count][1] = val & 0xff;
    (*count)++;
}

/*
 * HDR: frame length through the kernel control. The kernel keeps the frame
 * that spans a change off the link: its short frame comes with fewer lines
 * and the receiver stays shifted by them.
 */
static RESULT OS02H10_SetVblankHdr(OS02H10_Context_t *pOS02H10Ctx)
{
    struct v4l2_control ctrl = {
        .id = V4L2_CID_VBLANK,
        .value = pOS02H10Ctx->vts - pOS02H10Ctx->SensorMode.size.height,
    };

    if (ioctl(pOS02H10Ctx->subdev, VIDIOC_S_CTRL, &ctrl) < 0) {
        TRACE(OS02H10_ERROR, "%s: vblank %d failed, error %d (%s)\n", __func__, ctrl.value,
              errno, strerror(errno));
        return RET_FAILURE;
    }
    pOS02H10Ctx->vts_kernel = pOS02H10Ctx->vts;

    return RET_SUCCESS;
}

/*
 * Exposure, frame length, both gains and the conversion gain with one update
 * write, in one transfer:
 * the sensor latches them for the same frame, so the exposure never exceeds the
 * frame length it is used with. Not streaming: only cached (the kernel writes
 * its own values at stream start, the first update after it writes these).
 */
static RESULT OS02H10_WriteExposureState(OS02H10_Context_t *pOS02H10Ctx)
{
    uint32_t vblank = pOS02H10Ctx->vts - OS02H10_VTS_FIXED;
    uint32_t dgain_h = ((pOS02H10Ctx->dgain >> 8) & 0x7) << 4;
    uint8_t regs[OS02H10_MAX_MSGS - 2][2];
    uint32_t count = 0;
    RESULT result;

    if (!pOS02H10Ctx->Streaming)
        return RET_SUCCESS;

    /* HDR: a longer frame before the exposure that may need it, a shorter one after */
    if (pOS02H10Ctx->enableHdr && pOS02H10Ctx->vts > pOS02H10Ctx->vts_kernel) {
        result = OS02H10_SetVblankHdr(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "SetVblankHdr");
    }

    if (pOS02H10Ctx->enableHdr)
        dgain_h |= (pOS02H10Ctx->dgain_short >> 8) & 0x7;

    OS02H10_AddReg(regs, &count, OS02H10_REG_EXPOSURE, pOS02H10Ctx->exp >> 8);
    OS02H10_AddReg(regs, &count, OS02H10_REG_EXPOSURE + 1, pOS02H10Ctx->exp);
    if (!pOS02H10Ctx->enableHdr) {
        OS02H10_AddReg(regs, &count, OS02H10_REG_VBLANK, vblank >> 8);
        OS02H10_AddReg(regs, &count, OS02H10_REG_VBLANK + 1, vblank);
    }
    OS02H10_AddReg(regs, &count, OS02H10_REG_AGAIN, pOS02H10Ctx->again);
    OS02H10_AddReg(regs, &count, OS02H10_REG_DGAIN_H, dgain_h);
    OS02H10_AddReg(regs, &count, OS02H10_REG_DGAIN_L, pOS02H10Ctx->dgain);
    if (pOS02H10Ctx->enableHdr) {
        OS02H10_AddReg(regs, &count, OS02H10_REG_EXPOSURE_SHORT, pOS02H10Ctx->exp_short >> 8);
        OS02H10_AddReg(regs, &count, OS02H10_REG_EXPOSURE_SHORT + 1, pOS02H10Ctx->exp_short);
        OS02H10_AddReg(regs, &count, OS02H10_REG_AGAIN_SHORT, pOS02H10Ctx->again_short);
        OS02H10_AddReg(regs, &count, OS02H10_REG_DGAIN_SHORT_L, pOS02H10Ctx->dgain_short);
    }
    OS02H10_AddReg(regs, &count, OS02H10_REG_SCG,
                   !pOS02H10Ctx->hcg ? OS02H10_SCG_LCG :
                   pOS02H10Ctx->enableHdr ? OS02H10_SCG_HDR_HCG : OS02H10_SCG_HCG);
    OS02H10_AddReg(regs, &count, OS02H10_REG_UPDATE, OS02H10_UPDATE);

    TRACE(OS02H10_DEBUG, "%s: exposure %u rows, vts %u, again %d, dgain %d, hcg %d\n", __func__,
          pOS02H10Ctx->exp, pOS02H10Ctx->vts, pOS02H10Ctx->again, pOS02H10Ctx->dgain, pOS02H10Ctx->hcg);
    result = OS02H10_WriteRegs(pOS02H10Ctx, OS02H10_PAGE_CIS,
                               (const uint8_t (*)[2])regs, count);
    if (result != RET_SUCCESS)
        pOS02H10Ctx->Resync = BOOL_TRUE;    /* the next update retries */
    CHECK_RESULT_RET(result, "WriteExposureState");

    if (pOS02H10Ctx->enableHdr && pOS02H10Ctx->vts < pOS02H10Ctx->vts_kernel) {
        result = OS02H10_SetVblankHdr(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "SetVblankHdr");
    }

    return OS02H10_UpdateFps(pOS02H10Ctx, pOS02H10Ctx->vts);
}

/*
 * Analogue gain codes change the gain in steps of 1/16 below 2x, 1/8 below 4x,
 * 1/4 below 8x and 1/2 up to 15.5x (bench: the codes in between repeat the
 * step below). The code is rounded down to a step.
 */
static int32_t OS02H10_AgainStep(int32_t a)
{
    if (a >= 8 * OS02H10_AGAIN_ONE)
        a &= ~7;
    else if (a >= 4 * OS02H10_AGAIN_ONE)
        a &= ~3;
    else if (a >= 2 * OS02H10_AGAIN_ONE)
        a &= ~1;
    return a;
}

/* Analogue gain on its steps up to 15.5x; the digital gain applies the remainder */
static void OS02H10_SplitGain(float gain, int32_t *again, int32_t *dgain)
{
    int32_t a = (int32_t)(gain * OS02H10_AGAIN_ONE);
    int32_t d;

    a = MAX(a, OS02H10_AGAIN_ONE);
    a = MIN(a, OS02H10_AGAIN_MAX);
    a = OS02H10_AgainStep(a);

    d = (int32_t)roundf(gain * OS02H10_AGAIN_ONE * OS02H10_DGAIN_ONE / a);
    d = MAX(d, OS02H10_DGAIN_ONE);
    d = MIN(d, OS02H10_DGAIN_MAX);

    *again = a;
    *dgain = d;
}

static inline float OS02H10_CtrlsToGain(int32_t again, int32_t dgain)
{
    return ((float)again / OS02H10_AGAIN_ONE) * ((float)dgain / OS02H10_DGAIN_ONE);
}

static RESULT OS02H10_SetSensorModeData(OS02H10_Context_t *pOS02H10Ctx, size_t index)
{
    if (pOS02H10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    if (index >= ARRAY_SIZE(pos02h10_mode_info)) {
        TRACE(OS02H10_ERROR, "%s: Sensor mode index %zu out of range\n", __func__, index);
        return RET_OUTOFRANGE;
    }

    memcpy(&pOS02H10Ctx->SensorMode, &pos02h10_mode_info[index], sizeof(pOS02H10Ctx->SensorMode));

    return RET_SUCCESS;
}

static RESULT OS02H10_IsiCreateIss(IsiSensorInstanceConfig_t *pConfig)
{
    RESULT result = RET_SUCCESS;
    OS02H10_Context_t *pOS02H10Ctx;
    char i2c_file_path[PATH_MAX];

    memset(i2c_file_path, 0, PATH_MAX);

    if (!pConfig || !pConfig->pSensor)
        return (RET_NULL_POINTER);

    pOS02H10Ctx = (OS02H10_Context_t *)malloc(sizeof(OS02H10_Context_t));
    if (!pOS02H10Ctx) {
        return (RET_OUTOFMEM);
    }

    MEMSET(pOS02H10Ctx, 0, sizeof(OS02H10_Context_t));
    pOS02H10Ctx->i2c_fd = -1;

    result = HalAddRef(pConfig->HalHandle);
    if (result != RET_SUCCESS) {
        goto error_free_ctx;
    }

    pOS02H10Ctx->IsiCtx.HalHandle = pConfig->HalHandle;
    pOS02H10Ctx->IsiCtx.pSensor = pConfig->pSensor;
    pOS02H10Ctx->Configured = BOOL_FALSE;
    pOS02H10Ctx->Streaming = BOOL_FALSE;
    pOS02H10Ctx->TestPattern = BOOL_FALSE;
    pOS02H10Ctx->hdr_ratio = 1.0f;

    result = OS02H10_SetSensorModeData(pOS02H10Ctx, pConfig->SensorModeIndex);
    if (result != RET_SUCCESS) {
        TRACE(OS02H10_ERROR, "%s: Set sensor mode data failed! (%d)\n", __func__, result);
        goto error_hal_del_ref;
    }

    TRACE(OS02H10_INFO, "%s - sensor i2c bus: %d, sensor i2c addr: 0x%x\n", __func__,
          pConfig->I2cBusNum, pConfig->SlaveAddr);
    pOS02H10Ctx->i2c_addr = pConfig->SlaveAddr;
    pOS02H10Ctx->subdev = HalGetFdHandle(pConfig->HalHandle, HAL_MODULE_SENSOR);

    sprintf(i2c_file_path, "/dev/i2c-%d", pConfig->I2cBusNum);
    pOS02H10Ctx->i2c_fd = open(i2c_file_path, O_RDWR);
    if (pOS02H10Ctx->i2c_fd < 0) {
        TRACE(OS02H10_ERROR, "%s: unable to open /dev/i2c-%d, error %d (%s)\n",
              __func__, pConfig->I2cBusNum, errno, strerror(errno));
        result = RET_FAILURE;
        goto error_hal_del_ref;
    }

    if (pConfig->I2cAfBusNum >= 0) {
        TRACE(OS02H10_WARN, "%s: af i2c bus %d ignored, no AF support\n", __func__,
              pConfig->I2cAfBusNum);
    }
    pOS02H10Ctx->SensorMode.af_mode = ISI_SENSOR_AF_MODE_NOTSUPP;

    pConfig->hSensor = (IsiSensorHandle_t)pOS02H10Ctx;

    return (result);

error_hal_del_ref:
    (void)HalDelRef(pConfig->HalHandle);
error_free_ctx:
    free(pOS02H10Ctx);
    pOS02H10Ctx = NULL;
    return (result);
}

static RESULT OS02H10_IsiReleaseIss(IsiSensorHandle_t handle)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    RESULT cur_result = RET_SUCCESS;

    if (pOS02H10Ctx == NULL)
        return (RET_WRONG_HANDLE);

    cur_result = OS02H10_IsiSetStreamingIss(pOS02H10Ctx, BOOL_FALSE);
    UPDATE_RESULT_LOG(result, cur_result, "SetStreaming off");
    cur_result = OS02H10_IsiSetPowerIss(pOS02H10Ctx, BOOL_FALSE);
    UPDATE_RESULT_LOG(result, cur_result, "SetPower off");
    (void)HalDelRef(pOS02H10Ctx->IsiCtx.HalHandle);
    close(pOS02H10Ctx->i2c_fd);
    MEMSET(pOS02H10Ctx, 0, sizeof(OS02H10_Context_t));
    free(pOS02H10Ctx);
    pOS02H10Ctx = NULL;
    return (result);
}

static RESULT OS02H10_IsiGetModeIss(IsiSensorHandle_t handle, IsiMode_t *pMode)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }
    if (pMode == NULL) {
        return (RET_NULL_POINTER);
    }
    memcpy(pMode, &(pOS02H10Ctx->SensorMode), sizeof(pOS02H10Ctx->SensorMode));

    return (RET_SUCCESS);
}

static RESULT OS02H10_IsiSetModeIss(IsiSensorHandle_t handle, IsiMode_t *pMode)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle\n", __func__);
        return (RET_WRONG_HANDLE);
    }
    if (pMode == NULL) {
        return (RET_NULL_POINTER);
    }

    if (pMode->index >= ARRAY_SIZE(pos02h10_mode_info)) {
        TRACE(OS02H10_ERROR, "%s: Unsupported sensor mode %u\n", __func__, pMode->index);
        return (RET_NOTSUPP);
    }

    return (RET_SUCCESS);
}

static RESULT OS02H10_IsiHalEnumModeIss(HalHandle_t HalHandle, IsiEnumMode_t *pEnumMode)
{
    HalContext_t *pHalCtx = HalHandle;
    if (pHalCtx == NULL || pEnumMode == NULL) {
        return RET_NULL_POINTER;
    }

    if (pEnumMode->index >= ARRAY_SIZE(pos02h10_mode_info))
        return RET_OUTOFRANGE;

    for (uint32_t i = 0; i < ARRAY_SIZE(pos02h10_mode_info); i++) {
        if (pos02h10_mode_info[i].index == pEnumMode->index) {
            memcpy(&pEnumMode->mode, &pos02h10_mode_info[i], sizeof(IsiMode_t));
            return RET_SUCCESS;
        }
    }

    return RET_NOTSUPP;
}

static RESULT OS02H10_IsiEnumModeIss(IsiSensorHandle_t handle, IsiEnumMode_t *pEnumMode)
{
    RESULT result = RET_SUCCESS;
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL || pOS02H10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    result = OS02H10_IsiHalEnumModeIss(pOS02H10Ctx->IsiCtx.HalHandle, pEnumMode);
    CHECK_RESULT_RET(result, "sensor enum mode");

    return result;
}

static RESULT OS02H10_IsiGetCapsIss(IsiSensorHandle_t handle, IsiCaps_t *pCaps)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    if (pOS02H10Ctx == NULL)
        return (RET_WRONG_HANDLE);

    if (pCaps == NULL) {
        return (RET_NULL_POINTER);
    }

    if (!pOS02H10Ctx->Configured) {
        result = OS02H10_IsiSetupIss(handle, pCaps);
        CHECK_RESULT_RET(result, "Setup");
    }

    pCaps->BusWidth = pOS02H10Ctx->SensorMode.bit_width;
    pCaps->Mode = ISI_MODE_BAYER;
    pCaps->FieldSelection = ISI_FIELDSEL_BOTH;
    pCaps->YCSequence = ISI_YCSEQ_YCBYCR;
    pCaps->Conv422 = ISI_CONV422_COSITED;
    pCaps->BPat = pOS02H10Ctx->SensorMode.bayer_pattern;
    pCaps->HPol = ISI_HPOL_REFPOS;
    pCaps->VPol = ISI_VPOL_POS;
    pCaps->Edge = ISI_EDGE_RISING;
    pCaps->Resolution.width = pOS02H10Ctx->SensorMode.size.width;
    pCaps->Resolution.height = pOS02H10Ctx->SensorMode.size.height;
    pCaps->SmiaMode = ISI_SMIA_OFF;
    pCaps->MipiLanes = ISI_MIPI_2LANES;
    pCaps->MipiMode = ISI_MIPI_MODE_RAW_12;

    TRACE(OS02H10_INFO, "got caps - width %d height %d buswidth %d\n",
          pCaps->Resolution.width, pCaps->Resolution.height, pCaps->BusWidth);
    return (result);
}

/* The sensor is off here; it starts each stream with the kernel driver's control defaults */
static RESULT OS02H10_AecSetModeParameters(OS02H10_Context_t *pOS02H10Ctx)
{
    pOS02H10Ctx->AecIntegrationTimeIncrement = pOS02H10Ctx->one_line_exp_time;
    pOS02H10Ctx->AecMinIntegrationTime =
        pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MinIntegrationLine;
    pOS02H10Ctx->AecMaxIntegrationTime =
        pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MaxIntegrationLine;
    pOS02H10Ctx->AecGainIncrement = OS02H10_MIN_GAIN_STEP;

    pOS02H10Ctx->vts = pOS02H10Ctx->original_vts;
    pOS02H10Ctx->exp = OS02H10_EXP_KERNEL_DEFAULT;
    pOS02H10Ctx->again = OS02H10_AGAIN_ONE;
    pOS02H10Ctx->dgain = OS02H10_DGAIN_ONE;
    pOS02H10Ctx->AecCurIntegrationTime = pOS02H10Ctx->exp * pOS02H10Ctx->one_line_exp_time;
    pOS02H10Ctx->AecCurGain = pOS02H10Ctx->AecMinGain;
    pOS02H10Ctx->hdr_hcg = false;

    if (pOS02H10Ctx->enableHdr) {
        pOS02H10Ctx->exp_short = OS02H10_EXP_SHORT_KERNEL_DEFAULT;
        pOS02H10Ctx->again_short = OS02H10_AGAIN_ONE;
        pOS02H10Ctx->dgain_short = OS02H10_DGAIN_ONE;
        pOS02H10Ctx->AecCurIntegrationTimeLong = pOS02H10Ctx->AecCurIntegrationTime;
        pOS02H10Ctx->AecCurGainLong = pOS02H10Ctx->AecCurGain;
        pOS02H10Ctx->AecCurIntegrationTime =
            pOS02H10Ctx->exp_short * pOS02H10Ctx->one_line_exp_time;
    }

    TRACE(OS02H10_INFO, "%s: integration time %f, gain %f, vts %u\n", __func__,
          pOS02H10Ctx->AecCurIntegrationTime, pOS02H10Ctx->AecCurGain, pOS02H10Ctx->vts);
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiSetupIss(IsiSensorHandle_t handle, const IsiCaps_t *pCaps)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pCaps == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid configuration (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    if (pOS02H10Ctx->Streaming != BOOL_FALSE) {
        return RET_WRONG_STATE;
    }

    pOS02H10Ctx->one_line_exp_time =
        (float)(pOS02H10Ctx->SensorMode.ae_info.one_line_exp_time_ns) / 1000000000;
    pOS02H10Ctx->MaxIntegrationLine = pOS02H10Ctx->SensorMode.ae_info.max_integration_time;
    pOS02H10Ctx->MinIntegrationLine = pOS02H10Ctx->SensorMode.ae_info.min_integration_time;
    pOS02H10Ctx->gain_accuracy = pOS02H10Ctx->SensorMode.ae_info.gain_accuracy;
    pOS02H10Ctx->AecMaxGain = (float)(pOS02H10Ctx->SensorMode.ae_info.max_gain) /
                              pOS02H10Ctx->gain_accuracy;
    pOS02H10Ctx->AecMinGain = (float)(pOS02H10Ctx->SensorMode.ae_info.min_gain) /
                              pOS02H10Ctx->gain_accuracy;

    pOS02H10Ctx->AecMinIris = OS02H10_IRIS_MIN_VAL;
    pOS02H10Ctx->AecMaxIris = OS02H10_IRIS_MAX_VAL;

    pOS02H10Ctx->enableHdr = pOS02H10Ctx->SensorMode.hdr_mode != SENSOR_MODE_LINEAR;
    pOS02H10Ctx->original_vts = pOS02H10Ctx->enableHdr ? OS02H10_VTS_FIXED : OS02H10_VTS_30FPS;
    pOS02H10Ctx->unlimit_fps = 0;
    pOS02H10Ctx->unlimit_fps_vts_changed = 0;
    pOS02H10Ctx->flicker_fps_mode = ISI_AE_ANTIBANDING_MODE_OFF;

    pOS02H10Ctx->MaxFps = pOS02H10Ctx->SensorMode.fps;
    pOS02H10Ctx->CurrFps = pOS02H10Ctx->MaxFps;

    TRACE(OS02H10_INFO, "%s - width %d height %d buswidth %d, MinGain %f MaxGain %f, MaxIntegrationLine %u\n",
          __func__, pOS02H10Ctx->SensorMode.size.width, pOS02H10Ctx->SensorMode.size.height,
          pOS02H10Ctx->SensorMode.bit_width, pOS02H10Ctx->AecMinGain, pOS02H10Ctx->AecMaxGain,
          pOS02H10Ctx->MaxIntegrationLine);

    memcpy(&pOS02H10Ctx->CapsConfig, pCaps, sizeof(pOS02H10Ctx->CapsConfig));

    result = OS02H10_AecSetModeParameters(pOS02H10Ctx);
    CHECK_RESULT_RET(result, "AecSetModeParameters");

    pOS02H10Ctx->Configured = BOOL_TRUE;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiCheckConnectionIss(IsiSensorHandle_t handle)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02H10_IsiGetRevisionIss(IsiSensorHandle_t handle, uint32_t *pValue)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL) {
        return RET_NULL_POINTER;
    }

    if (!pValue)
        return (RET_NULL_POINTER);

    *pValue = OS02H10_CHIP_ID;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiSetStreamingIss(IsiSensorHandle_t handle, bool_t is_on)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    TRACE(OS02H10_INFO, "%s: %d\n", __func__, is_on);
    pOS02H10Ctx->Streaming = is_on;
    /* The kernel powers the sensor and writes its controls after this */
    pOS02H10Ctx->Resync = is_on;
    pOS02H10Ctx->vts_kernel = 0;

    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetGainLimitsIss(IsiSensorHandle_t handle, float *pMinGain, float *pMaxGain)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinGain == NULL) || (pMaxGain == NULL)) {
        TRACE(OS02H10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinGain = pOS02H10Ctx->AecMinGain;
    *pMaxGain = pOS02H10Ctx->AecMaxGain;

    return RET_SUCCESS;
}

static inline int OS02H10_getFlickerPeaksPerSec(IsiSensorAntibandingMode_t mode)
{
    for (size_t i = 0; i < ARRAY_SIZE(flickerPeaksPerSecMap); i++) {
        if (flickerPeaksPerSecMap[i].mode == mode) {
            return flickerPeaksPerSecMap[i].value;
        }
    }
    return 0;
}

/* VTS closest to requestedVts whose frame time is a whole number of flicker periods */
static RESULT OS02H10_getNewVtsAntiFlicker(OS02H10_Context_t *pOS02H10Ctx, uint32_t requestedVts,
                                           uint32_t *outClosestVts)
{
    uint32_t closestVts = requestedVts;
    int peaks = 0;
    int difference = INT_MAX;
    int minDifference = INT_MAX;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return RET_FAILURE;
    }

    peaks = OS02H10_getFlickerPeaksPerSec(pOS02H10Ctx->flicker_fps_mode);
    if (peaks == 0) {
        if (pOS02H10Ctx->unlimit_fps && pOS02H10Ctx->unlimit_fps_vts_changed)
            *outClosestVts = requestedVts;
        else
            *outClosestVts = pOS02H10Ctx->original_vts;
        return RET_SUCCESS;
    }

    for (int i = 1; i < peaks; ++i) {
        uint32_t candidateVts = i / (peaks * pOS02H10Ctx->one_line_exp_time);
        if (candidateVts < pOS02H10Ctx->SensorMode.size.height || candidateVts < pOS02H10Ctx->original_vts)
            continue;

        difference = abs((int)requestedVts - (int)candidateVts);
        if (difference < minDifference) {
            minDifference = difference;
            closestVts = candidateVts;
        }

        if (candidateVts > requestedVts && difference > minDifference) {
            break;
        }
    }
    *outClosestVts = closestVts;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiUnlimitFpsIss(IsiSensorHandle_t handle, float maxIntegrationTime)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (!pOS02H10Ctx) {
        return RET_NULL_POINTER;
    }

    /* HDR: VTS stays at the mode value (flicker aside), the 3A drives the short exposure */
    if (pOS02H10Ctx->enableHdr)
        return RET_SUCCESS;

    pOS02H10Ctx->unlimit_fps = 1;

    if (maxIntegrationTime < 0)
        pOS02H10Ctx->MaxIntegrationLine = OS02H10_VTS_MAX - OS02H10_EXPOSURE_MARGIN;
    else
        pOS02H10Ctx->MaxIntegrationLine =
            MIN((uint32_t)(maxIntegrationTime / pOS02H10Ctx->one_line_exp_time),
                OS02H10_VTS_MAX - OS02H10_EXPOSURE_MARGIN);
    TRACE(OS02H10_INFO, "%s: set MaxIntegrationLine to %u\n", __func__,
          pOS02H10Ctx->MaxIntegrationLine);
    pOS02H10Ctx->AecMaxIntegrationTime =
        pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MaxIntegrationLine;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiLimitFpsIss(IsiSensorHandle_t handle)
{
    RESULT result = RET_SUCCESS;
    uint32_t current_vts = 0;
    uint32_t new_vts = 0;
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (!pOS02H10Ctx) {
        return RET_NULL_POINTER;
    }

    if (pOS02H10Ctx->enableHdr)
        return RET_SUCCESS;

    current_vts = pOS02H10Ctx->vts;

    pOS02H10Ctx->unlimit_fps = 0;
    pOS02H10Ctx->unlimit_fps_vts_changed = 0;

    new_vts = pOS02H10Ctx->original_vts;
    if (pOS02H10Ctx->flicker_fps_mode != ISI_AE_ANTIBANDING_MODE_OFF) {
        result = OS02H10_getNewVtsAntiFlicker(pOS02H10Ctx, pOS02H10Ctx->original_vts, &new_vts);
        CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
    }

    if (current_vts != new_vts) {
        pOS02H10Ctx->exp = MIN(pOS02H10Ctx->exp, new_vts - OS02H10_EXPOSURE_MARGIN);
        pOS02H10Ctx->vts = new_vts;
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        pOS02H10Ctx->AecCurIntegrationTime = pOS02H10Ctx->exp * pOS02H10Ctx->one_line_exp_time;
    }

    pOS02H10Ctx->MaxIntegrationLine = new_vts - OS02H10_EXPOSURE_MARGIN;
    TRACE(OS02H10_INFO, "%s: vts %u -> %u, MaxIntegrationLine %u\n", __func__,
          current_vts, new_vts, pOS02H10Ctx->MaxIntegrationLine);
    pOS02H10Ctx->AecMaxIntegrationTime =
        pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MaxIntegrationLine;
    return result;
}

static RESULT OS02H10_IsiGetIrisLimitsIss(IsiSensorHandle_t handle, float *pMinIris, float *pMaxIris)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIris == NULL) || (pMaxIris == NULL)) {
        TRACE(OS02H10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIris = pOS02H10Ctx->AecMinIris;
    *pMaxIris = pOS02H10Ctx->AecMaxIris;

    return RET_SUCCESS;
}

static RESULT OS02H10_IsiSetIrisLimitsIss(IsiSensorHandle_t handle, float minIris, float maxIris)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    pOS02H10Ctx->AecMinIris = minIris;
    pOS02H10Ctx->AecMaxIris = maxIris;

    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetIntegrationTimeLimitsIss(IsiSensorHandle_t handle,
                                                     float *pMinIntegrationTime,
                                                     float *pMaxIntegrationTime)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIntegrationTime == NULL) || (pMaxIntegrationTime == NULL)) {
        TRACE(OS02H10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIntegrationTime = pOS02H10Ctx->AecMinIntegrationTime;
    *pMaxIntegrationTime = pOS02H10Ctx->AecMaxIntegrationTime;

    TRACE(OS02H10_DEBUG, "%s: min %f, max %f\n", __func__, *pMinIntegrationTime, *pMaxIntegrationTime);
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetAbsoluteIntegrationTimeLimitsIss(IsiSensorHandle_t handle,
                                                             float *pMinIntegrationTime,
                                                             float *pMaxIntegrationTime)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIntegrationTime == NULL) || (pMaxIntegrationTime == NULL)) {
        TRACE(OS02H10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIntegrationTime = OS02H10_EXP_MIN_LINES * pOS02H10Ctx->one_line_exp_time;
    *pMaxIntegrationTime = (pOS02H10Ctx->enableHdr ? OS02H10_EXP_SHORT_MAX :
                            OS02H10_VTS_MAX - OS02H10_EXPOSURE_MARGIN) * pOS02H10Ctx->one_line_exp_time;

    return RET_SUCCESS;
}

/* Gain get functions */

static RESULT OS02H10_IsiGetGainIss(IsiSensorHandle_t handle, float *pSetGain)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetGain == NULL) {
        return (RET_NULL_POINTER);
    }

    *pSetGain = pOS02H10Ctx->AecCurGain;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetGainIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pIncr == NULL)
        return (RET_NULL_POINTER);

    *pIncr = pOS02H10Ctx->AecGainIncrement;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetIrisIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pIncr == NULL)
        return (RET_NULL_POINTER);

    *pIncr = 1;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetLongGainIss(IsiSensorHandle_t handle, float *pSetGain)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetGain == NULL) {
        return (RET_NULL_POINTER);
    }

    *pSetGain = pOS02H10Ctx->enableHdr ? pOS02H10Ctx->AecCurGainLong : pOS02H10Ctx->AecCurGain;
    return RET_SUCCESS;
}

/*
 * HDR: the 3A sets the short exposure and gain and asks for a long/short ratio.
 * The long exposure takes rows first (L <= VTS - 63) and gain for the rest;
 * the ratio actually set is returned. All of it goes in one update.
 */
static RESULT OS02H10_HdrExposureControl(OS02H10_Context_t *pOS02H10Ctx, float NewGain,
                                         float NewIntegrationTime, uint8_t *pNumberOfFramesToSkip,
                                         float *pSetGain, float *pSetIntegrationTime,
                                         float *hdr_ratio)
{
    float line = pOS02H10Ctx->one_line_exp_time;
    float lef_sens = pOS02H10Ctx->hcg ? OS02H10_HCG_FACTOR : 1.0f;
    float short_it, short_gain, long_it, long_gain, long_ev;
    uint32_t exp, exp_short, long_max;
    int32_t again, dgain, again_short, dgain_short;
    RESULT result;

    if (hdr_ratio == NULL)
        return RET_NULL_POINTER;
    /* Below 1 or NaN (HDR AE not configured yet): equal exposures */
    if (!(hdr_ratio[0] >= 1.0f))
        hdr_ratio[0] = 1.0f;
    pOS02H10Ctx->hdr_ratio = hdr_ratio[0];

    exp_short = roundf(NewIntegrationTime / line);
    exp_short = MAX(exp_short, pOS02H10Ctx->MinIntegrationLine);
    exp_short = MIN(exp_short, pOS02H10Ctx->MaxIntegrationLine);
    short_it = exp_short * line;

    NewGain = MAX(NewGain, pOS02H10Ctx->AecMinGain);
    NewGain = MIN(NewGain, pOS02H10Ctx->AecMaxGain);
    OS02H10_SplitGain(NewGain, &again_short, &dgain_short);
    short_gain = OS02H10_CtrlsToGain(again_short, dgain_short);

    long_ev = short_it * short_gain * hdr_ratio[0] / lef_sens;
    long_max = pOS02H10Ctx->vts - OS02H10_EXPOSURE_MARGIN - OS02H10_EXP_SHORT_MAX;
    exp = roundf(long_ev / line);
    exp = MAX(exp, OS02H10_EXP_MIN_LINES);
    exp = MIN(exp, long_max);
    long_it = exp * line;
    long_gain = long_ev / long_it;
    long_gain = MAX(long_gain, pOS02H10Ctx->AecMinGain);
    long_gain = MIN(long_gain, pOS02H10Ctx->AecMaxGain);
    OS02H10_SplitGain(long_gain, &again, &dgain);
    long_gain = OS02H10_CtrlsToGain(again, dgain);

    *pNumberOfFramesToSkip = 0U;
    if (pOS02H10Ctx->Resync || pOS02H10Ctx->hdr_hcg != pOS02H10Ctx->hcg ||
        exp != pOS02H10Ctx->exp || again != pOS02H10Ctx->again || dgain != pOS02H10Ctx->dgain ||
        exp_short != pOS02H10Ctx->exp_short || again_short != pOS02H10Ctx->again_short ||
        dgain_short != pOS02H10Ctx->dgain_short) {
        pOS02H10Ctx->exp = exp;
        pOS02H10Ctx->again = again;
        pOS02H10Ctx->dgain = dgain;
        pOS02H10Ctx->exp_short = exp_short;
        pOS02H10Ctx->again_short = again_short;
        pOS02H10Ctx->dgain_short = dgain_short;
        pOS02H10Ctx->hdr_hcg = pOS02H10Ctx->hcg;
        pOS02H10Ctx->Resync = BOOL_FALSE;

        TRACE(OS02H10_DEBUG, "%s: long %u rows again %d dgain %d hcg %d, short %u rows again %d dgain %d, vts %u\n",
              __func__, exp, again, dgain, pOS02H10Ctx->hcg, exp_short, again_short, dgain_short,
              pOS02H10Ctx->vts);
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        *pNumberOfFramesToSkip = 1U;
    }

    pOS02H10Ctx->AecCurIntegrationTime = short_it;
    pOS02H10Ctx->AecCurGain = short_gain;
    pOS02H10Ctx->AecCurIntegrationTimeLong = long_it;
    /* With HCG: ahdr takes the stitch ratio from long gain x time / short gain x time */
    pOS02H10Ctx->AecCurGainLong = long_gain * lef_sens;

    hdr_ratio[0] = (long_it * long_gain * lef_sens) / (short_it * short_gain);
    *pSetGain = short_gain;
    *pSetIntegrationTime = short_it;
    TRACE(OS02H10_DEBUG, "%s: short Ti=%f g=%f, long Ti=%f g=%f, ratio %f\n", __func__,
          short_it, short_gain, long_it, long_gain, hdr_ratio[0]);
    return RET_SUCCESS;
}

/* Gain set functions */

static RESULT OS02H10_IsiSetGainIss(IsiSensorHandle_t handle, float NewGain,
                                    float *pSetGain, float *hdr_ratio)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    int32_t again = 0, dgain = 0;

    if (pOS02H10Ctx == NULL || pOS02H10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    if (pSetGain == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02H10Ctx->enableHdr) {
        float ratio[2] = { pOS02H10Ctx->hdr_ratio, 1.0f };
        float it;
        uint8_t skip;

        return OS02H10_HdrExposureControl(pOS02H10Ctx, NewGain, pOS02H10Ctx->AecCurIntegrationTime,
                                          &skip, pSetGain, &it, ratio);
    }

    NewGain = MAX(NewGain, pOS02H10Ctx->AecMinGain);
    NewGain = MIN(NewGain, pOS02H10Ctx->AecMaxGain);
    OS02H10_SplitGain(NewGain, &again, &dgain);

    if (pOS02H10Ctx->Resync || again != pOS02H10Ctx->again || dgain != pOS02H10Ctx->dgain) {
        pOS02H10Ctx->again = again;
        pOS02H10Ctx->dgain = dgain;
        TRACE(OS02H10_DEBUG, "%s: gain %f -> again %d dgain %d\n", __func__, NewGain, again, dgain);
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        pOS02H10Ctx->Resync = BOOL_FALSE;
    }

    pOS02H10Ctx->AecCurGain = OS02H10_CtrlsToGain(again, dgain);
    *pSetGain = pOS02H10Ctx->AecCurGain;
    TRACE(OS02H10_DEBUG, "%s: g=%f\n", __func__, *pSetGain);
    return result;
}

/* Integration time get functions */

static RESULT OS02H10_IsiGetIntegrationTimeIss(IsiSensorHandle_t handle, float *pSetIntegrationTime)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime)
        return (RET_NULL_POINTER);

    *pSetIntegrationTime = pOS02H10Ctx->AecCurIntegrationTime;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetIntegrationTimeIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pIncr)
        return (RET_NULL_POINTER);

    *pIncr = pOS02H10Ctx->AecIntegrationTimeIncrement;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetLongIntegrationTimeIss(IsiSensorHandle_t handle, float *pSetIntegrationTime)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime)
        return (RET_NULL_POINTER);

    *pSetIntegrationTime = pOS02H10Ctx->enableHdr ? pOS02H10Ctx->AecCurIntegrationTimeLong :
                                                    pOS02H10Ctx->AecCurIntegrationTime;
    return RET_SUCCESS;
}

/*
 * Exposure in rows and the frame length it needs: VTS stretches for a long
 * exposure (unlimited fps only) and shrinks back towards the original VTS.
 */
static RESULT OS02H10_ComputeExposure(OS02H10_Context_t *pOS02H10Ctx, float NewIntegrationTime,
                                      uint32_t *pExp, uint32_t *pVts)
{
    uint32_t current_vts = pOS02H10Ctx->vts;
    uint32_t new_vts = current_vts;
    uint32_t exp;
    RESULT result;

    exp = roundf(NewIntegrationTime / pOS02H10Ctx->one_line_exp_time);
    exp = MAX(exp, pOS02H10Ctx->MinIntegrationLine);
    exp = MIN(exp, pOS02H10Ctx->MaxIntegrationLine);

    if (pOS02H10Ctx->original_vts - OS02H10_EXPOSURE_MARGIN > pOS02H10Ctx->MaxIntegrationLine) {
        pOS02H10Ctx->MaxIntegrationLine = pOS02H10Ctx->original_vts - OS02H10_EXPOSURE_MARGIN;
        pOS02H10Ctx->AecMaxIntegrationTime =
            pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MaxIntegrationLine;
        TRACE(OS02H10_DEBUG, "%s: set MaxIntegrationLine to %u\n", __func__,
              pOS02H10Ctx->MaxIntegrationLine);
    }

    if (exp + OS02H10_EXPOSURE_MARGIN > current_vts || current_vts > pOS02H10Ctx->original_vts) {
        new_vts = MAX(exp + OS02H10_EXPOSURE_MARGIN, pOS02H10Ctx->original_vts);
        pOS02H10Ctx->unlimit_fps_vts_changed =
            new_vts > pOS02H10Ctx->original_vts && pOS02H10Ctx->unlimit_fps;

        if (pOS02H10Ctx->flicker_fps_mode != ISI_AE_ANTIBANDING_MODE_OFF) {
            result = OS02H10_getNewVtsAntiFlicker(pOS02H10Ctx, new_vts, &new_vts);
            CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
        }
        new_vts = MIN(new_vts, OS02H10_VTS_MAX);
        if (!pOS02H10Ctx->unlimit_fps)
            new_vts = current_vts;
    }

    *pExp = MIN(exp, new_vts - OS02H10_EXPOSURE_MARGIN);
    *pVts = new_vts;
    return RET_SUCCESS;
}

/* Integration time set functions */

static RESULT OS02H10_IsiSetIntegrationTimeIss(IsiSensorHandle_t handle,
                                               float NewIntegrationTime,
                                               float *pSetIntegrationTime,
                                               uint8_t *pNumberOfFramesToSkip,
                                               float *hdr_ratio)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t exp = 0;
    uint32_t vts = 0;

    if (!pOS02H10Ctx) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime || !pNumberOfFramesToSkip) {
        TRACE(OS02H10_ERROR, "%s: Invalid parameter (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    if (!pOS02H10Ctx->Streaming) {
        TRACE(OS02H10_ERROR, "%s: sensor not streaming\n", __func__);
        return RET_FAILURE;
    }

    if (pOS02H10Ctx->enableHdr) {
        float ratio[2] = { pOS02H10Ctx->hdr_ratio, 1.0f };
        float gain;

        return OS02H10_HdrExposureControl(pOS02H10Ctx, pOS02H10Ctx->AecCurGain, NewIntegrationTime,
                                          pNumberOfFramesToSkip, &gain, pSetIntegrationTime, ratio);
    }

    result = OS02H10_ComputeExposure(pOS02H10Ctx, NewIntegrationTime, &exp, &vts);
    CHECK_RESULT_RET(result, "ComputeExposure");

    *pNumberOfFramesToSkip = 0U;
    if (pOS02H10Ctx->Resync || exp != pOS02H10Ctx->exp || vts != pOS02H10Ctx->vts) {
        pOS02H10Ctx->exp = exp;
        pOS02H10Ctx->vts = vts;
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        pOS02H10Ctx->Resync = BOOL_FALSE;
        *pNumberOfFramesToSkip = 1U;
    }

    pOS02H10Ctx->AecCurIntegrationTime = exp * pOS02H10Ctx->one_line_exp_time;
    *pSetIntegrationTime = pOS02H10Ctx->AecCurIntegrationTime;
    TRACE(OS02H10_DEBUG, "%s: Ti=%f\n", __func__, *pSetIntegrationTime);
    return result;
}

/* Exposure and gain in one write, so they apply to the same frame */
static RESULT OS02H10_IsiExposureControlIss(IsiSensorHandle_t handle, float NewGain,
                                            float NewIntegrationTime,
                                            uint8_t *pNumberOfFramesToSkip,
                                            float *pSetGain, float *pSetIntegrationTime,
                                            float *hdr_ratio)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    int32_t again = 0, dgain = 0;
    uint32_t exp = 0;
    uint32_t vts = 0;

    TRACE(OS02H10_DEBUG, "%s: enter with NewIntegrationTime: %f, NewGain: %f\n",
          __func__, NewIntegrationTime, NewGain);

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pNumberOfFramesToSkip == NULL) || (pSetGain == NULL) || (pSetIntegrationTime == NULL)) {
        TRACE(OS02H10_ERROR, "%s: Invalid parameter (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    /* Skip silently when PRE_STREAMOFF has paused 3A; trailing calls are expected. */
    if (!pOS02H10Ctx->Streaming) {
        return RET_SUCCESS;
    }

    if (NewIntegrationTime == 0 || NewGain == 0) {
        TRACE(OS02H10_ERROR, "%s: Invalid parameter (NewIntegrationTime or NewGain is 0)\n", __func__);
        return (RET_WRONG_CONFIG);
    }

    if (pOS02H10Ctx->enableHdr)
        return OS02H10_HdrExposureControl(pOS02H10Ctx, NewGain, NewIntegrationTime,
                                          pNumberOfFramesToSkip, pSetGain,
                                          pSetIntegrationTime, hdr_ratio);

    result = OS02H10_ComputeExposure(pOS02H10Ctx, NewIntegrationTime, &exp, &vts);
    CHECK_RESULT_RET(result, "ComputeExposure");

    NewGain = MAX(NewGain, pOS02H10Ctx->AecMinGain);
    NewGain = MIN(NewGain, pOS02H10Ctx->AecMaxGain);
    OS02H10_SplitGain(NewGain, &again, &dgain);

    *pNumberOfFramesToSkip = 0U;
    if (pOS02H10Ctx->Resync || exp != pOS02H10Ctx->exp || vts != pOS02H10Ctx->vts ||
        again != pOS02H10Ctx->again || dgain != pOS02H10Ctx->dgain) {
        pOS02H10Ctx->exp = exp;
        pOS02H10Ctx->vts = vts;
        pOS02H10Ctx->again = again;
        pOS02H10Ctx->dgain = dgain;
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        pOS02H10Ctx->Resync = BOOL_FALSE;
        *pNumberOfFramesToSkip = 1U;
    }

    pOS02H10Ctx->AecCurIntegrationTime = exp * pOS02H10Ctx->one_line_exp_time;
    pOS02H10Ctx->AecCurGain = OS02H10_CtrlsToGain(again, dgain);
    *pSetIntegrationTime = pOS02H10Ctx->AecCurIntegrationTime;
    *pSetGain = pOS02H10Ctx->AecCurGain;
    TRACE(OS02H10_DEBUG, "%s: Ti=%f g=%f\n", __func__, *pSetIntegrationTime, *pSetGain);
    return result;
}

static RESULT OS02H10_IsiExposureControlExpandedIss(IsiSensorHandle_t handle, float NewGain,
                                                    float NewIntegrationTime, float NewIris,
                                                    uint8_t *pNumberOfFramesToSkip,
                                                    float *pSetGain, float *pSetIntegrationTime,
                                                    float *pSetIris, float *hdr_ratio)
{
    RESULT result = RET_SUCCESS;

    if (pSetIris) {
        result = OS02H10_IsiSetIrisIss(handle, NewIris);
        CHECK_RESULT_RET(result, "SetIris");
        *pSetIris = NewIris;
    }

    result = OS02H10_IsiExposureControlIss(handle, NewGain, NewIntegrationTime,
                                           pNumberOfFramesToSkip, pSetGain,
                                           pSetIntegrationTime, hdr_ratio);
    CHECK_RESULT_RET(result, "ExposureControl");
    return result;
}

static RESULT OS02H10_IsiGetFpsIss(IsiSensorHandle_t handle, uint32_t *pFps)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pFps == NULL)
        return (RET_NULL_POINTER);

    *pFps = pOS02H10Ctx->CurrFps;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiSetFpsIss(IsiSensorHandle_t handle, uint32_t Fps)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02H10_IsiSetFlickerFpsIss(IsiSensorHandle_t handle, uint32_t flickerMode)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t current_vts = 0;
    uint32_t base_vts = 0;
    uint32_t requested_vts = 0;

    if (!pOS02H10Ctx) {
        return RET_NULL_POINTER;
    }

    TRACE(OS02H10_DEBUG, "%s: set sensor flickerMode = %u\n", __func__, flickerMode);

    if (pOS02H10Ctx->flicker_fps_mode == flickerMode) {
        return RET_SUCCESS;
    }
    if (flickerMode > ISI_AE_ANTIBANDING_MODE_AUTO) {
        TRACE(OS02H10_INFO, "%s: Invalid flickerMode (%u), setting ISI_AE_ANTIBANDING_MODE_AUTO instead.\n",
              __func__, flickerMode);
        flickerMode = ISI_AE_ANTIBANDING_MODE_AUTO;
    }
    pOS02H10Ctx->flicker_fps_mode = flickerMode;

    if (pOS02H10Ctx->enableHdr) {
        /* Frame length only; the short exposure limits do not depend on it */
        result = OS02H10_getNewVtsAntiFlicker(pOS02H10Ctx, pOS02H10Ctx->original_vts, &requested_vts);
        CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
        requested_vts = MAX(MIN(requested_vts, OS02H10_VTS_MAX), pOS02H10Ctx->original_vts);
        if (requested_vts != pOS02H10Ctx->vts) {
            pOS02H10Ctx->vts = requested_vts;
            pOS02H10Ctx->exp = MIN(pOS02H10Ctx->exp, requested_vts - OS02H10_EXPOSURE_MARGIN -
                                   OS02H10_EXP_SHORT_MAX);
            pOS02H10Ctx->AecCurIntegrationTimeLong = pOS02H10Ctx->exp * pOS02H10Ctx->one_line_exp_time;
            result = OS02H10_WriteExposureState(pOS02H10Ctx);
            CHECK_RESULT_RET(result, "WriteExposureState");
        }
        TRACE(OS02H10_INFO, "%s: flickerMode %u, vts %u, fps %u\n", __func__,
              flickerMode, requested_vts, pOS02H10Ctx->CurrFps);
        return RET_SUCCESS;
    }

    current_vts = pOS02H10Ctx->vts;

    base_vts = current_vts;
    if (current_vts > pOS02H10Ctx->original_vts) {
        base_vts = MAX(pOS02H10Ctx->exp + OS02H10_EXPOSURE_MARGIN, pOS02H10Ctx->original_vts);
        pOS02H10Ctx->unlimit_fps_vts_changed =
            base_vts > pOS02H10Ctx->original_vts && pOS02H10Ctx->unlimit_fps;
    }

    result = OS02H10_getNewVtsAntiFlicker(pOS02H10Ctx, base_vts, &requested_vts);
    CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
    requested_vts = MAX(MIN(requested_vts, OS02H10_VTS_MAX), pOS02H10Ctx->original_vts);

    if (current_vts != requested_vts) {
        pOS02H10Ctx->exp = MIN(pOS02H10Ctx->exp, requested_vts - OS02H10_EXPOSURE_MARGIN);
        pOS02H10Ctx->vts = requested_vts;
        TRACE(OS02H10_DEBUG, "%s: vts %u -> %u, exposure %u rows\n", __func__,
              current_vts, requested_vts, pOS02H10Ctx->exp);
        result = OS02H10_WriteExposureState(pOS02H10Ctx);
        CHECK_RESULT_RET(result, "WriteExposureState");
        pOS02H10Ctx->AecCurIntegrationTime = pOS02H10Ctx->exp * pOS02H10Ctx->one_line_exp_time;
    }

    pOS02H10Ctx->MaxIntegrationLine = requested_vts - OS02H10_EXPOSURE_MARGIN;
    pOS02H10Ctx->AecMaxIntegrationTime =
        pOS02H10Ctx->one_line_exp_time * pOS02H10Ctx->MaxIntegrationLine;

    TRACE(OS02H10_INFO, "%s: flickerMode %u, vts %u, fps %u\n", __func__,
          flickerMode, requested_vts, pOS02H10Ctx->CurrFps);
    return result;
}

static RESULT OS02H10_IsiGetAutoFpsInfoIss(IsiSensorHandle_t handle, IsiAutoFps_t *pAutoFpsInfo)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02H10_IsiGetStartEvIss(IsiSensorHandle_t handle, uint64_t *pStartEv)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02H10_IsiGetIspStatusIss(IsiSensorHandle_t handle, IsiIspStatus_t *pIspStatus)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    if (pOS02H10Ctx == NULL || pOS02H10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_WRONG_HANDLE;
    }

    if (pIspStatus == NULL)
        return RET_NULL_POINTER;

    pIspStatus->useSensorAE = false;
    pIspStatus->useSensorBLC = false;
    pIspStatus->useSensorAWB = false;

    return RET_SUCCESS;
}

/* Colour bars; the other bits of the register keep their reset value */
static RESULT OS02H10_IsiSetTpgIss(IsiSensorHandle_t handle, IsiTpg_t Tpg)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    const uint8_t regs[][2] = {
        { OS02H10_REG_TEST_PATTERN,
          OS02H10_RPC_READ_END_EN | (Tpg.enable ? OS02H10_TEST_PATTERN_ENABLE : 0) },
        { OS02H10_REG_UPDATE, OS02H10_UPDATE },
    };

    if (pOS02H10Ctx == NULL || pOS02H10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02H10Ctx->Configured != BOOL_TRUE)
        return RET_WRONG_STATE;

    result = OS02H10_WriteRegs(pOS02H10Ctx, OS02H10_PAGE_CIS, regs, ARRAY_SIZE(regs));
    CHECK_RESULT_RET(result, "write test pattern");

    pOS02H10Ctx->TestPattern = Tpg.enable;
    return result;
}

static RESULT OS02H10_IsiGetTpgIss(IsiSensorHandle_t handle, IsiTpg_t *Tpg)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t value = 0;

    if (pOS02H10Ctx == NULL || pOS02H10Ctx->IsiCtx.HalHandle == NULL || Tpg == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02H10Ctx->Configured != BOOL_TRUE)
        return RET_WRONG_STATE;

    result = OS02H10_ReadReg(pOS02H10Ctx, OS02H10_PAGE_CIS, OS02H10_REG_TEST_PATTERN, &value);
    CHECK_RESULT_RET(result, "read test pattern");

    Tpg->enable = (value & OS02H10_TEST_PATTERN_ENABLE) ? 1 : 0;
    if (Tpg->enable) {
        Tpg->pattern = value;
    }
    pOS02H10Ctx->TestPattern = Tpg->enable;

    return result;
}

static RESULT OS02H10_IsiFocusCreateIss(IsiSensorHandle_t handle)
{
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiFocusReleaseIss(IsiSensorHandle_t handle)
{
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiFocusGetCalibrateIss(IsiSensorHandle_t handle, IsiFocusCalibAttr_t *pFocusCalib)
{
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiFocusSetIss(IsiSensorHandle_t handle, IsiFocusPos_t *pPos)
{
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiFocusGetIss(IsiSensorHandle_t handle, IsiFocusPos_t *pPos)
{
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiSetAgainDgainIss(IsiSensorHandle_t handle, IsiUserGain_t Gain)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    int32_t again, dgain;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    again = (int32_t)roundf(Gain.again * OS02H10_AGAIN_ONE);
    if ((again < OS02H10_AGAIN_ONE) || (again > OS02H10_AGAIN_MAX)) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor again (%f)\n", __func__, Gain.again);
        return (RET_OUTOFRANGE);
    }
    again = OS02H10_AgainStep(again);

    dgain = (int32_t)roundf(Gain.dgain * OS02H10_DGAIN_ONE);
    if ((dgain < OS02H10_DGAIN_ONE) || (dgain > OS02H10_DGAIN_MAX)) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor dgain (%f)\n", __func__, Gain.dgain);
        return (RET_OUTOFRANGE);
    }

    pOS02H10Ctx->again = again;
    pOS02H10Ctx->dgain = dgain;
    result = OS02H10_WriteExposureState(pOS02H10Ctx);
    CHECK_RESULT_RET(result, "WriteExposureState");
    pOS02H10Ctx->AecCurGain = OS02H10_CtrlsToGain(again, dgain);

    return result;
}

/* hcg_lef is the conversion gain, HDR: of the long exposure; the short one stays LCG */
static RESULT OS02H10_IsiSetHCGIss(IsiSensorHandle_t handle, bool hcg_lef, bool hcg_sef1, bool hcg_sef2)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;
    float ratio[2], gain, it;
    uint8_t skip;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    TRACE(OS02H10_INFO, "%s: %d\n", __func__, hcg_lef);
    pOS02H10Ctx->hcg = hcg_lef;
    /* Before the first exposure update of a stream the kernel values are pending: that update writes it */
    if (pOS02H10Ctx->Resync)
        return RET_SUCCESS;

    if (!pOS02H10Ctx->enableHdr)
        return OS02H10_WriteExposureState(pOS02H10Ctx);

    /* HDR: the long exposure is recomputed for the new sensitivity, in the same update */
    if (hcg_lef == pOS02H10Ctx->hdr_hcg || !pOS02H10Ctx->Streaming)
        return RET_SUCCESS;
    ratio[0] = pOS02H10Ctx->hdr_ratio;
    ratio[1] = 1.0f;
    return OS02H10_HdrExposureControl(pOS02H10Ctx, pOS02H10Ctx->AecCurGain,
                                      pOS02H10Ctx->AecCurIntegrationTime, &skip, &gain, &it, ratio);
}

static RESULT OS02H10_IsiGetHCGIss(IsiSensorHandle_t handle, bool *phcg_lef, bool *phcg_sef1, bool *phcg_sef2)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (phcg_lef == NULL || phcg_sef1 == NULL || phcg_sef2 == NULL)
        return (RET_NULL_POINTER);

    *phcg_lef = pOS02H10Ctx->hcg;
    *phcg_sef1 = false;
    *phcg_sef2 = false;
    return RET_SUCCESS;
}

static RESULT OS02H10_IsiGetIrisIss(IsiSensorHandle_t handle, float *pSetIris)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetIris == NULL)
        return (RET_NULL_POINTER);

    *pSetIris = 1.0;
    return RET_SUCCESS;
}

/* Fixed iris */
RESULT OS02H10_IsiSetIrisIss(IsiSensorHandle_t handle, const float NewIris)
{
    OS02H10_Context_t *pOS02H10Ctx = (OS02H10_Context_t *)handle;

    if (pOS02H10Ctx == NULL) {
        TRACE(OS02H10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (NewIris < OS02H10_IRIS_MIN_VAL || NewIris > OS02H10_IRIS_MAX_VAL) {
        TRACE(OS02H10_ERROR, "%s: Invalid Iris %f\n", __func__, NewIris);
    }

    return RET_SUCCESS;
}

/* Long rows the ISP receives before the first short row: the fixed stagger */
static RESULT OS02H10_IsiGetHdrBlankingLinesIss(IsiSensorHandle_t handle, uint32_t *pBlankingLines,
                                                size_t elementCount)
{
    if (handle == NULL || pBlankingLines == NULL)
        return (RET_NULL_POINTER);

    if (elementCount != 2) {
        TRACE(OS02H10_ERROR, "%s: Invalid element count %zu, expected 2\n", __func__, elementCount);
        return RET_OUTOFRANGE;
    }

    pBlankingLines[0] = OS02H10_HDR_SHORT_EXP_MAX;
    pBlankingLines[1] = 0;
    return RET_SUCCESS;
}

RESULT OS02H10_IsiGetSensorIss(IsiSensor_t *pIsiSensor)
{
    RESULT result = RET_SUCCESS;
    static const char SensorName[16] = "OS02H10";

    if (pIsiSensor != NULL) {
        pIsiSensor->pszName = SensorName;
        pIsiSensor->pIsiCreateIss = OS02H10_IsiCreateIss;
        pIsiSensor->pIsiReleaseIss = OS02H10_IsiReleaseIss;
        pIsiSensor->pIsiGetModeIss = OS02H10_IsiGetModeIss;
        pIsiSensor->pIsiSetModeIss = OS02H10_IsiSetModeIss;
        pIsiSensor->pIsiEnumModeIss = OS02H10_IsiEnumModeIss;
        pIsiSensor->pIsiGetCapsIss = OS02H10_IsiGetCapsIss;
        pIsiSensor->pIsiSetupIss = OS02H10_IsiSetupIss;
        pIsiSensor->pIsiCheckConnectionIss = OS02H10_IsiCheckConnectionIss;
        pIsiSensor->pIsiGetRevisionIss = OS02H10_IsiGetRevisionIss;
        pIsiSensor->pIsiSetStreamingIss = OS02H10_IsiSetStreamingIss;
        pIsiSensor->pIsiReadRegIss = OS02H10_IsiReadRegIss;
        pIsiSensor->pIsiWriteRegIss = OS02H10_IsiWriteRegIss;

        /* AEC functions */
        pIsiSensor->pIsiGetGainLimitsIss = OS02H10_IsiGetGainLimitsIss;
        pIsiSensor->pIsiGetIrisLimitsIss = OS02H10_IsiGetIrisLimitsIss;
        pIsiSensor->pIsiSetIrisLimitsIss = OS02H10_IsiSetIrisLimitsIss;
        pIsiSensor->pIsiGetIntegrationTimeLimitsIss = OS02H10_IsiGetIntegrationTimeLimitsIss;
        pIsiSensor->pIsiGetAbsoluteIntegrationTimeLimitsIss = OS02H10_IsiGetAbsoluteIntegrationTimeLimitsIss;

        pIsiSensor->pIsiExposureControlIss = OS02H10_IsiExposureControlIss;
        pIsiSensor->pIsiExposureControlExpandedIss = OS02H10_IsiExposureControlExpandedIss;
        pIsiSensor->pIsiSetIntegrationTimeIss = OS02H10_IsiSetIntegrationTimeIss;

        /* Linear: one exposure reported as all; HDR: the 3A's exposure is the short one */
        pIsiSensor->pIsiGetLongIntegrationTimeIss = OS02H10_IsiGetLongIntegrationTimeIss;
        pIsiSensor->pIsiGetIntegrationTimeIss = OS02H10_IsiGetIntegrationTimeIss;
        pIsiSensor->pIsiGetShortIntegrationTimeIss = OS02H10_IsiGetIntegrationTimeIss;
        pIsiSensor->pIsiGetVSIntegrationTimeIss = OS02H10_IsiGetIntegrationTimeIss;

        pIsiSensor->pIsiGetLongGainIss = OS02H10_IsiGetLongGainIss;
        pIsiSensor->pIsiGetGainIss = OS02H10_IsiGetGainIss;
        pIsiSensor->pIsiGetShortGainIss = OS02H10_IsiGetGainIss;
        pIsiSensor->pIsiGetVSGainIss = OS02H10_IsiGetGainIss;

        pIsiSensor->pIsiGetGainIncrementIss = OS02H10_IsiGetGainIncrementIss;
        pIsiSensor->pIsiGetIrisIncrementIss = OS02H10_IsiGetIrisIncrementIss;
        pIsiSensor->pIsiGetIntegrationTimeIncrementIss = OS02H10_IsiGetIntegrationTimeIncrementIss;
        pIsiSensor->pIsiSetGainIss = OS02H10_IsiSetGainIss;
        pIsiSensor->pIsiGetFpsIss = OS02H10_IsiGetFpsIss;
        pIsiSensor->pIsiSetFpsIss = OS02H10_IsiSetFpsIss;
        pIsiSensor->pIsiSetFlickerFpsIss = OS02H10_IsiSetFlickerFpsIss;
        pIsiSensor->pIsiUnlimitFpsIss = OS02H10_IsiUnlimitFpsIss;
        pIsiSensor->pIsiLimitFpsIss = OS02H10_IsiLimitFpsIss;
        pIsiSensor->pIsiGetAutoFpsInfoIss = OS02H10_IsiGetAutoFpsInfoIss;
        pIsiSensor->pIsiGetStartEvIss = OS02H10_IsiGetStartEvIss;
        pIsiSensor->pIsiGetIrisIss = OS02H10_IsiGetIrisIss;
        pIsiSensor->pIsiSetIrisIss = OS02H10_IsiSetIrisIss;
        pIsiSensor->pIsiGetHdrBlankingLinesIss = OS02H10_IsiGetHdrBlankingLinesIss;

        /* SENSOR ISP */
        pIsiSensor->pIsiGetIspStatusIss = OS02H10_IsiGetIspStatusIss;

        /* SENSOR OTHER FUNC */
        pIsiSensor->pIsiSetPowerIss = OS02H10_IsiSetPowerIss;
        pIsiSensor->pIsiSetTpgIss = OS02H10_IsiSetTpgIss;
        pIsiSensor->pIsiGetTpgIss = OS02H10_IsiGetTpgIss;

        /* AF */
        pIsiSensor->pIsiFocusCreateIss = OS02H10_IsiFocusCreateIss;
        pIsiSensor->pIsiFocusReleaseIss = OS02H10_IsiFocusReleaseIss;
        pIsiSensor->pIsiFocusGetCalibrateIss = OS02H10_IsiFocusGetCalibrateIss;
        pIsiSensor->pIsiFocusSetIss = OS02H10_IsiFocusSetIss;
        pIsiSensor->pIsiFocusGetIss = OS02H10_IsiFocusGetIss;
        pIsiSensor->pIsiSetAgainDgainIss = OS02H10_IsiSetAgainDgainIss;
        pIsiSensor->pIsiSetHCGIss = OS02H10_IsiSetHCGIss;
        pIsiSensor->pIsiGetHCGIss = OS02H10_IsiGetHCGIss;
    } else {
        result = RET_NULL_POINTER;
    }

    return (result);
}

/*****************************************************************************
 * each sensor driver need declare this struct for isi load
 *****************************************************************************/
IsiCamDrvConfig_t IsiCamDrvConfig = {
    .CameraDriverID = 0x9012,
    .pIsiHalEnumModeIss = OS02H10_IsiHalEnumModeIss,
    .pIsiGetSensorIss = OS02H10_IsiGetSensorIss,
};
