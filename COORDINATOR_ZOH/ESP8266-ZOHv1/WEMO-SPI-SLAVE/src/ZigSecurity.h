#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <bearssl/bearssl_aead.h>

// Zigbee R23, chapter 4 and Annex B. Run outside the radio timing window.
// The endpoint owns key selection, peer identity, replay checks and persistent
// outgoing frame counters. Never reuse a counter with the same key and EUI64.
namespace zigsec {

inline unsigned auxSize(uint8_t control) {
    return 5u + ((control & 0x20) ? 8u : 0u) + ((control & 0x18) == 8 ? 1u : 0u);
}

namespace detail {
inline void wipe(void *data, size_t len) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(data);
    while (len--) *p++ = 0;
}

// One Matyas-Meyer-Oseas compression step. CBC-MAC with a zero IV and
// one block gives the AES block encryption using BearSSL's constant-time AES.
inline void compress(uint8_t state[16], const uint8_t block[16]) {
    br_aes_ct_ctrcbc_keys aes;
    br_aes_ct_ctrcbc_init(&aes, state, 16);
    memset(state, 0, 16);
    br_aes_ct_ctrcbc_mac(&aes, state, block, 16);
    for (unsigned i = 0; i < 16; ++i) state[i] ^= block[i];
    wipe(&aes, sizeof aes);
}
}  // namespace detail

// Specialized keyed hash for one-octet inputs (B.1.4). The inner and outer
// MMO messages are 17 and 32 bytes long. The trailing bit counts are big-endian.
inline void derive(const uint8_t key[16], uint8_t keyType, uint8_t out[16]) {
    uint8_t block[16], inner[16] = {};
    for (unsigned i = 0; i < 16; ++i) block[i] = key[i] ^ 0x36;
    detail::compress(inner, block);
    memset(block, 0, sizeof block);
    block[0] = keyType;
    block[1] = 0x80;
    block[15] = 17 * 8;
    detail::compress(inner, block);

    for (unsigned i = 0; i < 16; ++i) block[i] = key[i] ^ 0x5c;
    memset(out, 0, 16);
    detail::compress(out, block);
    detail::compress(out, inner);
    memset(block, 0, sizeof block);
    block[0] = 0x80;
    block[14] = 1;
    detail::compress(out, block);
    detail::wipe(inner, sizeof inner);
}

namespace detail {
inline bool crypt(bool encrypt, const uint8_t key[16], uint8_t *packet,
                  size_t headerLen, size_t payloadLen, const uint8_t source[8]) {
    constexpr size_t maxFrame = 127, micLen = 4;
    if (!key || !packet || headerLen < 2 || headerLen > maxFrame - 5 - micLen ||
        payloadLen > maxFrame - 5 - micLen - headerLen) return false;
    const uint8_t *aux = packet + headerLen;
    const uint8_t control = aux[0];
    const unsigned extra = auxSize(control);
    const size_t aadLen = headerLen + extra;
    // Zigbee transmits security level zero and uses ENC-MIC-32 internally.
    if ((control & 0xc7) || aadLen + payloadLen + micLen > maxFrame) return false;
    if (control & 0x20) source = aux + 5;
    if (!source) return false;

    uint8_t nonce[13];
    memcpy(nonce, source, 8);
    memcpy(nonce + 8, aux + 1, 4);
    nonce[12] = control | 5;

    br_aes_ct_ctrcbc_keys aes;
    if (control & 0x10) {
        uint8_t derived[16];
        // Key identifier 2 uses the transport key, 3 uses the load key.
        derive(key, (control & 8) ? 2 : 0, derived);
        br_aes_ct_ctrcbc_init(&aes, derived, 16);
        wipe(derived, sizeof derived);
    } else {
        br_aes_ct_ctrcbc_init(&aes, key, 16);
    }
    br_ccm_context ccm;
    br_ccm_init(&ccm, &aes.vtable);
    bool ok = br_ccm_reset(&ccm, nonce, sizeof nonce, aadLen, payloadLen, micLen);
    if (ok) {
        // Include the effective security level in both AAD and nonce while
        // keeping the on-air auxiliary header intact.
        br_ccm_aad_inject(&ccm, packet, headerLen);
        br_ccm_aad_inject(&ccm, nonce + 12, 1);
        br_ccm_aad_inject(&ccm, aux + 1, extra - 1);
        br_ccm_flip(&ccm);
        uint8_t *payload = packet + aadLen;
        uint8_t *mic = payload + payloadLen;
        uint8_t scratch[maxFrame];
        memcpy(scratch, payload, payloadLen);
        br_ccm_run(&ccm, encrypt, scratch, payloadLen);
        ok = encrypt ? br_ccm_get_tag(&ccm, mic) == micLen
                     : br_ccm_check_tag(&ccm, mic) == 1;
        if (ok) memcpy(payload, scratch, payloadLen);
        wipe(scratch, payloadLen);
    }
    wipe(&ccm, sizeof ccm);
    wipe(&aes, sizeof aes);
    return ok;
}
}  // namespace detail

// packet = [NWK or APS header][auxiliary header][payload][4-byte MIC].
// The caller must validate that the entire buffer exists, including the MIC.
// Supply the network key for NWK or the link key for APS. All auxiliary fields
// are populated by the caller in wire order (LSB first). Supply source in the
// same order when the auxiliary header omits the EUI64. open() authenticates
// before returning any plaintext and leaves the packet unchanged on failure.
inline bool seal(const uint8_t key[16], uint8_t *packet, size_t headerLen,
                 size_t payloadLen, const uint8_t source[8] = nullptr) {
    return detail::crypt(true, key, packet, headerLen, payloadLen, source);
}

inline bool open(const uint8_t key[16], uint8_t *packet, size_t headerLen,
                 size_t payloadLen, const uint8_t source[8] = nullptr) {
    return detail::crypt(false, key, packet, headerLen, payloadLen, source);
}

}  // namespace zigsec
