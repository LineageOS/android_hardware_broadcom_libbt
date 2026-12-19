/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Wake on LE: instead of Broadcom sleep mode, which raises the host wake line
 * for any HCI traffic, program the controller to pulse the host wake line
 * only for advertisements of the remote's wake keys. The pulse length tells
 * the suspend firmware which key woke the host.
 */

#define LOG_TAG "bt_wole"

#include "bt_vendor_brcm.h"

#if (BT_WAKE_ON_LE == TRUE)

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <utils/Log.h>

#include "bt_hci_bdroid.h"

#define HCI_VSC_WAKE_ON_LE                  0xFE54
#define HCI_CMD_PREAMBLE_SIZE               3
#define HCI_EVT_CMD_CMPL_STATUS_RET_BYTE    5

/* Sub-commands of HCI_VSC_WAKE_ON_LE, which all start with WOLE_GROUP */
#define WOLE_GROUP                          0x05
#define WOLE_SET_PATTERN                    0x01
#define WOLE_SET_DEFAULT_HOST_WAKE          0x02
#define WOLE_SET_PULSE_TIME                 0x03
#define WOLE_ARM                            0x04

#define WOLE_PATTERN_LEN                    9
#define WOLE_PULSE_TIME_LEN                 3

/* Delays used by the Amlogic vendor library */
#define WOLE_START_DELAY_MS                 400
#define WOLE_ARM_INTERVAL_MS                800
#define WOLE_CMD_TIMEOUT_MS                 2000

static const uint8_t wole_pulse_time_power[WOLE_PULSE_TIME_LEN] = WOLE_PULSE_TIME_POWER;
static const uint8_t wole_pulse_time_netflix[WOLE_PULSE_TIME_LEN] = WOLE_PULSE_TIME_NETFLIX;
static const uint8_t wole_pattern[WOLE_PATTERN_LEN] = WOLE_MANUFACTURER_PATTERN;

static pthread_mutex_t wole_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t wole_cond = PTHREAD_COND_INITIALIZER;
static pthread_t wole_thread;
static bool wole_running;
static bool wole_stop;
static bool wole_cmd_done;

static void wole_deadline(struct timespec *ts, int ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L)
    {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

/* Waits for ms or until stopped, with wole_lock held. Returns false if stopped. */
static bool wole_sleep_locked(int ms)
{
    struct timespec ts;

    wole_deadline(&ts, ms);
    while (!wole_stop)
    {
        if (pthread_cond_timedwait(&wole_cond, &wole_lock, &ts) == ETIMEDOUT)
            break;
    }

    return !wole_stop;
}

static void wole_cback(void *p_mem)
{
    HC_BT_HDR *p_evt_buf = (HC_BT_HDR *) p_mem;
    uint8_t status = *((uint8_t *)(p_evt_buf + 1) + HCI_EVT_CMD_CMPL_STATUS_RET_BYTE);

    if (status != 0)
        ALOGE("Wake on LE command failed: status 0x%02x", status);

    pthread_mutex_lock(&wole_lock);
    wole_cmd_done = true;
    pthread_cond_broadcast(&wole_cond);
    pthread_mutex_unlock(&wole_lock);

    if (bt_vendor_cbacks)
        bt_vendor_cbacks->dealloc(p_evt_buf);
}

/* Sends one sub-command and waits for its completion, with wole_lock held */
static bool wole_send_locked(uint8_t sub_cmd, const uint8_t *data, uint8_t data_len,
                             const uint8_t *mask, uint8_t mask_len)
{
    HC_BT_HDR *p_buf = NULL;
    uint8_t *p;
    uint8_t param_len = 2 + data_len + mask_len;
    struct timespec ts;
    bool sent;

    if (wole_stop || !bt_vendor_cbacks)
        return false;

    p_buf = (HC_BT_HDR *) bt_vendor_cbacks->alloc(BT_HC_HDR_SIZE + HCI_CMD_PREAMBLE_SIZE +
                                                  param_len);
    if (!p_buf)
    {
        ALOGE("Wake on LE command 0x%02x aborted [no buffer]", sub_cmd);
        return false;
    }

    p_buf->event = MSG_STACK_TO_HC_HCI_CMD;
    p_buf->offset = 0;
    p_buf->layer_specific = 0;
    p_buf->len = HCI_CMD_PREAMBLE_SIZE + param_len;

    p = (uint8_t *) (p_buf + 1);
    *p++ = HCI_VSC_WAKE_ON_LE & 0xff;
    *p++ = HCI_VSC_WAKE_ON_LE >> 8;
    *p++ = param_len;
    *p++ = WOLE_GROUP;
    *p++ = sub_cmd;
    if (data_len)
    {
        memcpy(p, data, data_len);
        p += data_len;
    }
    if (mask_len)
        memcpy(p, mask, mask_len);

    wole_cmd_done = false;

    /* The completion callback runs on another thread and takes wole_lock */
    pthread_mutex_unlock(&wole_lock);
    sent = bt_vendor_cbacks->xmit_cb(HCI_VSC_WAKE_ON_LE, p_buf, wole_cback);
    pthread_mutex_lock(&wole_lock);

    if (!sent)
    {
        ALOGE("Wake on LE command 0x%02x not sent", sub_cmd);
        if (bt_vendor_cbacks)
            bt_vendor_cbacks->dealloc(p_buf);
        return false;
    }

    wole_deadline(&ts, WOLE_CMD_TIMEOUT_MS);
    while (!wole_cmd_done && !wole_stop)
    {
        if (pthread_cond_timedwait(&wole_cond, &wole_lock, &ts) == ETIMEDOUT)
        {
            ALOGE("Wake on LE command 0x%02x timed out", sub_cmd);
            return false;
        }
    }

    return wole_cmd_done;
}

/* Whether the host was last resumed by RTC, in which case it will suspend again */
static bool wole_rtc_wakeup(void)
{
    char evt = 0;
    int fd = open(WOLE_BTWAKE_EVT_PATH, O_RDONLY | O_CLOEXEC);

    if (fd < 0)
        return false;

    if (read(fd, &evt, 1) != 1)
        evt = 0;
    close(fd);

    return evt == '1';
}

static void *wole_thread_main(void *arg)
{
    static const uint8_t default_host_wake = 0x01;
    uint8_t mask[WOLE_PATTERN_LEN];

    memset(mask, 0xff, sizeof(mask));

    pthread_mutex_lock(&wole_lock);

    if (!wole_sleep_locked(WOLE_START_DELAY_MS))
        goto out;

    ALOGI("Configuring Wake on LE");
    wole_send_locked(WOLE_SET_PULSE_TIME, wole_pulse_time_power, WOLE_PULSE_TIME_LEN, NULL, 0);
    wole_send_locked(WOLE_SET_PULSE_TIME, wole_pulse_time_netflix, WOLE_PULSE_TIME_LEN, NULL, 0);
    wole_send_locked(WOLE_SET_DEFAULT_HOST_WAKE, &default_host_wake, 1, NULL, 0);
    wole_send_locked(WOLE_SET_PATTERN, wole_pattern, WOLE_PATTERN_LEN, mask, WOLE_PATTERN_LEN);

    /* Keep Wake on LE armed, like the Amlogic vendor library */
    while (wole_sleep_locked(WOLE_ARM_INTERVAL_MS))
    {
        if (!wole_rtc_wakeup())
            wole_send_locked(WOLE_ARM, NULL, 0, NULL, 0);
    }

out:
    pthread_mutex_unlock(&wole_lock);
    return NULL;
}

/*******************************************************************************
**
** Function        wole_set_mode
**
** Description     Starts Wake on LE in place of LPM, or stops it
**
** Returns         TRUE/FALSE
**
*******************************************************************************/
int wole_set_mode(uint8_t turn_on)
{
    int ret = TRUE;

    pthread_mutex_lock(&wole_lock);
    if (turn_on && !wole_running)
    {
        wole_stop = false;
        if (pthread_create(&wole_thread, NULL, wole_thread_main, NULL) == 0)
        {
            wole_running = true;
        }
        else
        {
            ALOGE("Failed to start Wake on LE thread");
            ret = FALSE;
        }
    }
    else if (!turn_on && wole_running)
    {
        wole_stop = true;
        pthread_cond_broadcast(&wole_cond);
        pthread_mutex_unlock(&wole_lock);
        pthread_join(wole_thread, NULL);
        pthread_mutex_lock(&wole_lock);
        wole_running = false;
    }
    pthread_mutex_unlock(&wole_lock);

    if (turn_on && bt_vendor_cbacks)
        bt_vendor_cbacks->lpm_cb(ret ? BT_VND_OP_RESULT_SUCCESS : BT_VND_OP_RESULT_FAIL);

    return ret;
}

#endif /* BT_WAKE_ON_LE == TRUE */
