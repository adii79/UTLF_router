#include "utlp_test_harness.h"
#include <string.h>

uint8_t  g_tx[CAP_MAX][UTLP_MAX_FRAME];
uint8_t  g_txlen[CAP_MAX];
int      g_txn;
uint32_t g_now;
int      g_joined;
int      g_lost;
int      g_status;
uint8_t  g_status_addr;

void phy_capture_reset(void)
{
    memset(g_tx, 0, sizeof(g_tx));
    memset(g_txlen, 0, sizeof(g_txlen));
    g_txn = 0;
    g_now = 0;
    g_joined = 0;
    g_lost = 0;
    g_status = 0;
    g_status_addr = 0;
}

int phy_send_cb(const uint8_t *buf, uint8_t len, int cmock_num_calls)
{
    (void)cmock_num_calls;
    if (g_txn < CAP_MAX && len <= UTLP_MAX_FRAME) {
        memcpy(g_tx[g_txn], buf, len);
        g_txlen[g_txn] = len;
        g_txn++;
    }
    return 0;
}

uint32_t phy_now_cb(int cmock_num_calls)
{
    (void)cmock_num_calls;
    return g_now;
}

void evt_joined_cb(const utlp_device_rec_t *d, int cmock_num_calls)
{
    (void)d; (void)cmock_num_calls;
    g_joined++;
}

void evt_lost_cb(const utlp_device_rec_t *d, int cmock_num_calls)
{
    (void)d; (void)cmock_num_calls;
    g_lost++;
}

void evt_status_cb(uint8_t addr, const utlp_status_t *s, int cmock_num_calls)
{
    (void)s; (void)cmock_num_calls;
    g_status++;
    g_status_addr = addr;
}

int cap_find_op(uint8_t opcode, int nth)
{
    int seen = 0;
    for (int i = 0; i < g_txn; i++) {
        if (g_txlen[i] >= UTLP_HDR_LEN && g_tx[i][4] == opcode) {
            if (seen == nth) {
                return i;
            }
            seen++;
        }
    }
    return -1;
}

int cap_count_op(uint8_t opcode)
{
    int n = 0;
    for (int i = 0; i < g_txn; i++) {
        if (g_txlen[i] >= UTLP_HDR_LEN && g_tx[i][4] == opcode) {
            n++;
        }
    }
    return n;
}

const uint8_t *cap_payload(int idx)
{
    return &g_tx[idx][UTLP_HDR_LEN];
}
