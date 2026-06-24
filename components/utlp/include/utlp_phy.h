/**
 * utlp_phy.h — UTLP physical-layer hooks.
 *
 * The protocol core calls these; they are implemented by the CC1101
 * driver on target (see components/cc1101) and by CMock in host unit
 * tests. Kept in their own header so the test build can mock exactly
 * this surface and nothing else.
 */
#ifndef UTLP_PHY_H
#define UTLP_PHY_H

#include <stdint.h>

/* Send a raw UTLP frame (header+payload, no CC1101 length/CRC bytes).
 * Returns 0 on success. */
int      utlp_phy_send(const uint8_t *buf, uint8_t len);

/* Park the radio on a channel index. */
void     utlp_phy_set_channel(uint8_t ch);

/* Monotonic router tick (microseconds on target). */
uint32_t utlp_phy_timestamp(void);

#endif /* UTLP_PHY_H */
