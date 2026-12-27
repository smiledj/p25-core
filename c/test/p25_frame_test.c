/*
 * Tests of c/p25/p25_frame.c: a whole call (HDU, LDU1 / LDU2 pairs, TDULC) built by the transmit side, behind some
 * random dibits, with random bit errors, through the receiver: the data units, NAC, link control, encryption sync
 * and every IMBE frame's parameters (after c/imbe's error correction).
 */
#include <stdio.h>
#include <string.h>

#include "imbe.h"
#include "p25_fec.h"
#include "p25_frame.h"
#include "p25_trunking.h"
#include "p25_tsbk.h"

static uint32_t rng = 11;
static uint32_t rnd(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

#define PAIRS 10
#define STREAM (300 + 396 + PAIRS * 2 * 864 + 216 + 100)
#define NAC 0x293

static uint8_t stream[STREAM];
static uint8_t u_sent[PAIRS * 2 * 9][88];

static const uint8_t tsbk_vectors[3][P25_TSBK_BYTES] = {
    {0x16, 0x00, 0x00, 0x40, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x5F, 0xCB},
    {0x34, 0x00, 0xE5, 0x05, 0xC0, 0x64, 0x01, 0xEE, 0x89, 0x90, 0x7F, 0xA6},
    {0x3C, 0x00, 0x00, 0x31, 0x64, 0x04, 0x2E, 0xF0, 0x65, 0x70, 0x78, 0x47},
};

static void encode_tsbk_test_vector(const uint8_t bytes[P25_TSBK_BYTES], uint8_t channel[P25_TSBK_DIBITS])
{
    static const uint8_t states[4][4] = {
        {0, 15, 12, 3}, {4, 11, 8, 7}, {13, 2, 1, 14}, {9, 6, 5, 10},
    };
    static const uint8_t pairs[16][2] = {
        {0, 2}, {2, 2}, {1, 3}, {3, 3}, {3, 2}, {1, 2}, {2, 3}, {0, 3},
        {3, 1}, {1, 1}, {2, 0}, {0, 0}, {0, 1}, {2, 1}, {1, 0}, {3, 0},
    };
    static const uint8_t interleave[P25_TSBK_DIBITS] = {
        0, 1, 8, 9, 16, 17, 24, 25, 32, 33, 40, 41, 48, 49, 56, 57, 64, 65, 72, 73, 80, 81, 88, 89, 96, 97,
        2, 3, 10, 11, 18, 19, 26, 27, 34, 35, 42, 43, 50, 51, 58, 59, 66, 67, 74, 75, 82, 83, 90, 91,
        4, 5, 12, 13, 20, 21, 28, 29, 36, 37, 44, 45, 52, 53, 60, 61, 68, 69, 76, 77, 84, 85, 92, 93,
        6, 7, 14, 15, 22, 23, 30, 31, 38, 39, 46, 47, 54, 55, 62, 63, 70, 71, 78, 79, 86, 87, 94, 95,
    };
    uint8_t coded[P25_TSBK_DIBITS];
    int state = 0;
    for (int i = 0; i < 49; i++) {
        int input = i == 48 ? 0 : (bytes[i / 4] >> (6 - 2 * (i % 4))) & 3;
        int pair = states[state][input];
        coded[i * 2] = pairs[pair][0];
        coded[i * 2 + 1] = pairs[pair][1];
        state = input;
    }
    for (int i = 0; i < P25_TSBK_DIBITS; i++) {
        channel[i] = coded[interleave[i]];
    }
}

static void put_dibit_bits(uint8_t *dibits, int offset, int count, uint64_t value)
{
    for (int i = 0; i < count; i++) {
        dibits[offset + i] = (uint8_t)((value >> (2 * (count - 1 - i))) & 3);
    }
}

static int check_tsdu(void)
{
    /* Decoded TSBK bytes are literal on-air vectors from the Mt Anakie capture,
       published in GopherTrunk's Apache-2.0 internal/radio/p25/phase1/tsbk_test.go. */
    uint8_t plain[32 + P25_TSDU_TSBK_COUNT * P25_TSBK_DIBITS];
    uint8_t air[360];
    uint8_t channel[P25_TSBK_DIBITS];
    for (int i = 0; i < P25_TSDU_TSBK_COUNT; i++) {
        p25_tsbk decoded;
        encode_tsbk_test_vector(tsbk_vectors[i], channel);
        int metric = p25_tsbk_decode(channel, &decoded);
        if (metric != 0 || !decoded.ok || memcmp(decoded.bytes, tsbk_vectors[i], P25_TSBK_BYTES) != 0) {
            printf("TSBK vector %d: metric %d, CRC %d, bytes", i, metric, decoded.ok);
            for (int j = 0; j < P25_TSBK_BYTES; j++) {
                printf(" %02X", decoded.bytes[j]);
            }
            printf("\n");
            return 1;
        }
        memcpy(plain + 32 + i * P25_TSBK_DIBITS, channel, P25_TSBK_DIBITS);
    }
    p25_tsbk decoded;
    encode_tsbk_test_vector(tsbk_vectors[0], channel);
    channel[17] ^= 3;
    if (p25_tsbk_decode(channel, &decoded) <= 0 || !decoded.ok ||
        memcmp(decoded.bytes, tsbk_vectors[0], P25_TSBK_BYTES) != 0) {
        printf("TSBK Viterbi correction failed\n");
        return 1;
    }
    uint8_t invalid[P25_TSBK_BYTES];
    memcpy(invalid, tsbk_vectors[0], sizeof(invalid));
    invalid[2] ^= 1;
    encode_tsbk_test_vector(invalid, channel);
    if (p25_tsbk_decode(channel, &decoded) != -1 || decoded.ok) {
        printf("TSBK CRC error was not rejected\n");
        return 1;
    }
    uint64_t nid = p25_bch63_encode((uint16_t)((NAC << 4) | P25_DUID_TSDU)) << 1;
    put_dibit_bits(plain, 0, 32, nid);
    memset(air, 0, sizeof(air));
    put_dibit_bits(air, 0, 24, P25_SYNC);
    int next = 0;
    for (int pos = 24; pos < (int)sizeof(air); pos++) {
        air[pos] = pos % 36 == 35 ? 2 : plain[next++];
    }
    if (next != (int)sizeof(plain)) {
        printf("TSDU test frame: consumed %d of %lu data dibits\n", next, (unsigned long)sizeof(plain));
        return 1;
    }

    p25_rx rx;
    p25_rx_init(&rx, P25_NAC_ANY);
    int got = -1;
    for (int i = 0; i < (int)sizeof(air); i++) {
        int duid = p25_rx_dibit(&rx, air[i]);
        if (duid >= 0) {
            got = duid;
        }
    }
    if (got != P25_DUID_TSDU || rx.frame.ntsbk != P25_TSDU_TSBK_COUNT) {
        printf("TSDU parser: DUID %X, TSBK count %d\n", got, rx.frame.ntsbk);
        return 1;
    }
    for (int i = 0; i < P25_TSDU_TSBK_COUNT; i++) {
        if (!rx.frame.tsbk[i].ok || memcmp(rx.frame.tsbk[i].bytes, tsbk_vectors[i], P25_TSBK_BYTES) != 0) {
            printf("TSDU parser: block %d CRC %d\n", i, rx.frame.tsbk[i].ok);
            return 1;
        }
    }
    p25_band_plan plan;
    p25_band_plan_reset(&plan);
    uint64_t frequency_hz = 0;
    if (!p25_band_plan_update(&plan, &rx.frame.tsbk[1]) ||
        !p25_band_plan_frequency(&plan, 0x0E, 5, &frequency_hz) || frequency_hz != 162112500) {
        printf("IDEN_UP_VU band-plan resolution failed: %llu Hz\n", (unsigned long long)frequency_hz);
        return 1;
    }
    p25_tsbk iden;
    memset(&iden, 0, sizeof(iden));
    iden.ok = 1;
    iden.opcode = 0x3D;
    memcpy(iden.payload, (const uint8_t[]){0x33, 0x27, 0xF8, 0x64, 0x01, 0xEE, 0x89, 0x90}, 8);
    if (!p25_band_plan_update(&plan, &iden) ||
        !p25_band_plan_frequency(&plan, 3, 5, &frequency_hz) || frequency_hz != 162112500) {
        printf("IDEN_UP band-plan resolution failed: %llu Hz\n", (unsigned long long)frequency_hz);
        return 1;
    }
    p25_tsbk grant_block;
    memset(&grant_block, 0, sizeof(grant_block));
    grant_block.ok = 1;
    grant_block.opcode = 0x00;
    memcpy(grant_block.payload, (const uint8_t[]){0x80, 0x40, 0x05, 0x12, 0x34, 0xAB, 0xCD, 0xEF}, 8);
    p25_group_grant grants[2];
    if (p25_group_grants(&grant_block, grants) != 1 || grants[0].channel_id != 4 ||
        grants[0].channel_number != 5 || grants[0].group_id != 0x1234 || grants[0].source_id != 0xABCDEF ||
        grants[0].service_options != 0x80) {
        printf("GRP_V_CH_GRANT parsing failed\n");
        return 1;
    }
    if (!p25_group_grant_matches_target(&grants[0], 0x1234) ||
        p25_group_grant_matches_target(&grants[0], 0x5678)) {
        printf("P25 grant target filtering failed\n");
        return 1;
    }
    p25_group_grant no_group = grants[0];
    no_group.group_id = 0;
    if (p25_group_grant_matches_target(&no_group, 0x1234)) {
        printf("P25 empty grant target filtering failed\n");
        return 1;
    }
    grant_block.opcode = 0x02;
    memcpy(grant_block.payload, (const uint8_t[]){0x40, 0x05, 0x12, 0x34, 0x50, 0x06, 0x56, 0x78}, 8);
    if (p25_group_grants(&grant_block, grants) != 2 || grants[0].channel_id != 4 ||
        grants[0].channel_number != 5 || grants[0].group_id != 0x1234 || grants[1].channel_id != 5 ||
        grants[1].channel_number != 6 || grants[1].group_id != 0x5678) {
        printf("GRP_V_CH_GRANT_UPDT parsing failed\n");
        return 1;
    }
    grant_block.opcode = 0x03;
    memcpy(grant_block.payload, (const uint8_t[]){0xC0, 0, 0x40, 0x05, 0x50, 0x06, 0x12, 0x34}, 8);
    if (p25_group_grants(&grant_block, grants) != 1 || grants[0].channel_id != 4 ||
        grants[0].channel_number != 5 || grants[0].group_id != 0x1234 || grants[0].service_options != 0xC0) {
        printf("GRP_V_CH_GRANT_UPDT_EXP parsing failed\n");
        return 1;
    }
    printf("TSDU: all three TSBKs decoded and CRC-checked\n");
    return 0;
}

static int build(void)
{
    int n = 0;
    for (int i = 0; i < 300; i++) {
        stream[n++] = (uint8_t)(rnd() & 3); /* noise before the call */
    }
    p25_es es = {{0}, P25_ALGID_CLEAR, 0, 0};
    p25_lc lc;
    memset(&lc, 0, sizeof(lc));
    lc.lco = 0x00;
    lc.tgid = 1;
    lc.src = 1234567;
    p25_lc_pack(&lc);
    n += p25_tx_hdu(stream + n, NAC, &es, 0, 1, 2);
    for (int p = 0; p < PAIRS; p++) {
        for (int half = 0; half < 2; half++) {
            uint8_t imbe[9][18];
            for (int k = 0; k < 9; k++) {
                uint8_t *u = u_sent[(p * 2 + half) * 9 + k];
                for (int i = 0; i < 88; i++) {
                    u[i] = (uint8_t)(rnd() & 1);
                }
                imbe_encode_frame(u, imbe[k]);
            }
            uint8_t lsd[2] = {(uint8_t)p, (uint8_t)(p + 1)};
            n += p25_tx_ldu(stream + n, NAC, half ? P25_DUID_LDU2 : P25_DUID_LDU1, (const uint8_t(*)[18])imbe, &lc,
                            &es, lsd, 2);
        }
    }
    n += p25_tx_tdulc(stream + n, NAC, &lc, 2);
    for (int i = 0; i < 100; i++) {
        stream[n++] = (uint8_t)(rnd() & 3);
    }
    return n;
}

typedef struct {
    int units, hdu, ldu, tdulc, lc_ok, es_ok, imbe_ok, imbe_total;
} result;

static result run(int n, double ber)
{
    static uint8_t rx_stream[STREAM];
    memcpy(rx_stream, stream, (size_t)n);
    uint32_t threshold = (uint32_t)(ber * 4294967295.0);
    for (int i = 0; i < n; i++) {
        for (int b = 0; b < 2; b++) {
            if (rnd() < threshold) {
                rx_stream[i] ^= (uint8_t)(1 << b);
            }
        }
    }
    static p25_rx rx;
    p25_rx_init(&rx, P25_NAC_ANY);
    result r;
    memset(&r, 0, sizeof(r));
    int ldu_index = 0;
    for (int i = 0; i < n; i++) {
        int duid = p25_rx_dibit(&rx, rx_stream[i]);
        if (duid < 0) {
            continue;
        }
        const p25_frame *f = &rx.frame;
        r.units++;
        if (f->nac != NAC) {
            continue;
        }
        if (duid == P25_DUID_HDU) {
            r.hdu++;
            r.es_ok += f->es.ok && f->es.algid == P25_ALGID_CLEAR && f->tgid == 1;
        } else if (duid == P25_DUID_LDU1 || duid == P25_DUID_LDU2) {
            /* which LDU of the call this is: from the LSD byte where it is intact, else the running count */
            r.ldu++;
            if (duid == P25_DUID_LDU1) {
                r.lc_ok += f->lc.ok && f->lc.tgid == 1 && f->lc.src == 1234567;
            } else {
                r.es_ok += f->es.ok && f->es.algid == P25_ALGID_CLEAR;
            }
            for (int k = 0; k < 9; k++) {
                uint8_t u[88];
                imbe_errors e;
                imbe_decode_frame(f->imbe[k], u, &e);
                r.imbe_total++;
                if (ldu_index < PAIRS * 2) {
                    r.imbe_ok += memcmp(u, u_sent[ldu_index * 9 + k], 88) == 0;
                }
            }
            ldu_index++;
        } else if (duid == P25_DUID_TDULC) {
            r.tdulc++;
            r.lc_ok += f->lc.ok && f->lc.tgid == 1 && f->lc.src == 1234567;
        }
    }
    return r;
}

/* p25_tx_ldu_ready(): the LDU's first air dibits don't change with the voice frames from there on (sent as soon as
   their frames are encoded), and not much more than that is held back */
/* TSBK bytes with LB set and the CRC made again (CRC-CCITT over the 10 bytes, inverted) */
static void tsbk_last_block(const uint8_t in[P25_TSBK_BYTES], uint8_t out[P25_TSBK_BYTES])
{
    memcpy(out, in, P25_TSBK_BYTES);
    out[0] |= 0x80;
    uint16_t crc = 0;
    for (int i = 0; i < 10; i++) {
        crc ^= (uint16_t)out[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    crc ^= 0xFFFF;
    out[10] = (uint8_t)(crc >> 8);
    out[11] = (uint8_t)crc;
}

/* The CRC (CRC-CCITT over the 10 bytes, inverted) put into bytes[10..11], leaving byte 0 (LB) as is. */
static void tsbk_crc(uint8_t bytes[P25_TSBK_BYTES])
{
    uint16_t crc = 0;
    for (int i = 0; i < 10; i++) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    crc ^= 0xFFFF;
    bytes[10] = (uint8_t)(crc >> 8);
    bytes[11] = (uint8_t)crc;
}

/* A TSDU of one TSBK (LB set) and right after it a TDU: both received, the TDU's sync not taken in by the TSDU */
static int check_tsdu_one_block(void)
{
    uint8_t block[P25_TSBK_BYTES];
    uint8_t plain[32 + P25_TSBK_DIBITS];
    uint8_t air[200 + 72];
    tsbk_last_block(tsbk_vectors[1], block);
    encode_tsbk_test_vector(block, plain + 32);
    put_dibit_bits(plain, 0, 32, p25_bch63_encode((uint16_t)((NAC << 4) | P25_DUID_TSDU)) << 1);
    put_dibit_bits(air, 0, 24, P25_SYNC);
    int n = 24, next = 0;
    while (next < (int)sizeof(plain)) {
        air[n] = (n % 36 == 35) ? 2 : plain[next++];
        n++;
    }
    if (n % 36 == 35) {
        air[n++] = 2; /* the status dibit after the last data dibit */
    }
    n += p25_tx_tdu(air + n, NAC, 2);

    p25_rx rx;
    p25_rx_init(&rx, P25_NAC_ANY);
    int got[4], ngot = 0, ntsbk = -1, ok = 0;
    for (int i = 0; i < n; i++) {
        int duid = p25_rx_dibit(&rx, air[i]);
        if (duid >= 0 && ngot < 4) {
            if (duid == P25_DUID_TSDU) {
                ntsbk = rx.frame.ntsbk;
                ok = rx.frame.tsbk[0].ok && rx.frame.tsbk[0].lb && !memcmp(rx.frame.tsbk[0].bytes, block, sizeof(block));
            }
            got[ngot++] = duid;
        }
    }
    if (ngot != 2 || got[0] != P25_DUID_TSDU || got[1] != P25_DUID_TDU || ntsbk != 1 || !ok) {
        printf("TSDU of one TSBK + TDU: %d units (first %X), %d TSBKs, block %s\n", ngot, ngot ? got[0] : -1, ntsbk,
               ok ? "ok" : "BAD");
        return 1;
    }
    printf("TSDU of one TSBK (LB) then a TDU: both received\n");
    return 0;
}

static int check_ldu_ready(void)
{
    static uint8_t a[9][18], b[9][18], la[864], lb[864];
    p25_lc lc;
    p25_es es;
    memset(&lc, 0, sizeof(lc));
    lc.tgid = 1;
    lc.src = 3027527;
    p25_lc_pack(&lc);
    memset(&es, 0, sizeof(es));
    es.algid = P25_ALGID_CLEAR;
    int bad = 0;
    for (int duid = P25_DUID_LDU1; duid <= P25_DUID_LDU2; duid += P25_DUID_LDU2 - P25_DUID_LDU1) {
        for (int n = 0; n <= 9; n++) {
            for (int k = 0; k < 9; k++) {
                for (int i = 0; i < 18; i++) {
                    a[k][i] = (uint8_t)rnd();
                    b[k][i] = (k < n) ? a[k][i] : (uint8_t)~a[k][i];
                }
            }
            p25_tx_ldu(la, NAC, duid, (const uint8_t(*)[18])a, &lc, &es, NULL, 2);
            p25_tx_ldu(lb, NAC, duid, (const uint8_t(*)[18])b, &lc, &es, NULL, 2);
            int first = 864;
            for (int i = 0; i < 864; i++) {
                if (la[i] != lb[i]) {
                    first = i;
                    break;
                }
            }
            int ready = p25_tx_ldu_ready(n);
            if (ready > first || first - ready > 4) {
                printf("LDU (DUID %X) with %d frames: ready %d, the first that changes %d\n", duid, n, ready, first);
                bad = 1;
            }
        }
    }
    printf(bad ? "FAILED: p25_tx_ldu_ready()\n" : "p25_tx_ldu_ready() holds for 0 - 9 frames\n");
    return bad;
}

/* The modem, finding the HDU's sync from nothing, gives no air for the 112 dibits from 78 after the sync on (docs of
   OpenDMR, p25.md): given as P25_DIBIT_ERASED, the header is still decoded (13 erasures; its RS(36,20) takes 14,
   two checks kept back); as zeros it is not. 78 .. 221 (16 erasures, after power on): not taken */
static int check_hdu_gap(void)
{
    static uint8_t h[400];
    p25_es es = {{1, 2, 3, 4, 5, 6, 7, 8, 9}, P25_ALGID_CLEAR, 0, 0};
    static const struct {
        int end, mark, flips; /* the air not given: 78 .. end - 1; marked erased; bit errors elsewhere */
        const char *what;
    } cases[] = {{190, 1, 0, "78 .. 189 marked erased"},
                 {190, 0, 0, "78 .. 189 as zeros"},
                 {190, 1, 1, "78 .. 189 marked erased, 1 bit wrong elsewhere"},
                 {222, 1, 0, "78 .. 221 marked erased"},
                 {222, 1, 2, "78 .. 221 marked erased, 2 bits wrong elsewhere"}};
    int bad = 0;
    for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        int ok = 0, wrong = 0, tries = 200;
        for (int t = 0; t < tries; t++) {
            uint16_t tg = (uint16_t)(rnd() & 0xFFFF);
            int n = p25_tx_hdu(h, NAC, &es, 0, tg, 2);
            for (int f = 0; f < cases[c].flips; f++) { /* in the HDU's codes, outside the gap */
                int at = 60 + (int)(rnd() % 300);
                at = at < 78 ? at : (at - 78 + cases[c].end) % (n - 2);
                h[at] ^= (uint8_t)(1 + (rnd() & 1));
            }
            p25_rx rx;
            p25_rx_init(&rx, P25_NAC_ANY);
            int got = 0;
            for (int i = 0; i < n + 40 && !got; i++) {
                uint8_t d = i < n ? h[i] : (uint8_t)(rnd() & 3);
                if (i >= 78 && i < cases[c].end) {
                    d = cases[c].mark ? (uint8_t)(P25_DIBIT_ERASED | (rnd() & 3)) : 0;
                }
                if (p25_rx_dibit(&rx, d) == P25_DUID_HDU) {
                    got = 1;
                    int right = rx.frame.tgid == tg && memcmp(rx.frame.es.mi, es.mi, 9) == 0;
                    ok += rx.frame.es.ok && right;
                    wrong += rx.frame.es.ok && !right;
                }
            }
        }
        printf("HDU without the air of %s: %d of %d decoded, %d taken wrong\n", cases[c].what, ok, tries, wrong);
        bad |= wrong > 0;
        bad |= (c == 0) && (ok != tries);
    }
    return bad;
}

/* p25_site_status(): RFSS_STS_BCAST (0x3A), NET_STS_BCAST (0x3B), ADJ_STS_BCAST (0x3C) on hand-made payload bytes. */
static int check_site_status(void)
{
    p25_tsbk block;
    p25_site_status_t s;
    memset(&block, 0, sizeof(block));
    block.ok = 1;
    block.mfid = 0;
    block.p = 0;

    /* ADJ_STS_BCAST (0x3C): neighbour system id 0x1A3, RFSS 0x02, site 0x14, downlink channel id 0x1 / number 0x234 */
    block.opcode = 0x3C;
    memcpy(block.payload, (const uint8_t[]){0x00, 0x31, 0xA3, 0x02, 0x14, 0x12, 0x34, 0x00}, 8);
    if (p25_site_status(&block, &s) != 0x3C || s.system_id != 0x1A3 || s.rfss != 0x02 || s.site != 0x14 ||
        s.channel_id != 0x1 || s.channel_number != 0x234) {
        printf("ADJ_STS_BCAST parsing failed: syid %03X rfss %u site %u ch %u/%u\n", s.system_id, s.rfss, s.site, s.channel_id,
               s.channel_number);
        return 1;
    }

    /* RFSS_STS_BCAST (0x3A): system id 0x1A3, RFSS 0x02, site 0x14, control channel id 0x1 / number 0x234 */
    block.opcode = 0x3A;
    memcpy(block.payload, (const uint8_t[]){0x00, 0x01, 0xA3, 0x02, 0x14, 0x12, 0x34, 0x00}, 8);
    if (p25_site_status(&block, &s) != 0x3A || s.system_id != 0x1A3 || s.rfss != 0x02 || s.site != 0x14 ||
        s.channel_id != 0x1 || s.channel_number != 0x234) {
        printf("RFSS_STS_BCAST parsing failed: syid %03X rfss %u site %u\n", s.system_id, s.rfss, s.site);
        return 1;
    }

    /* NET_STS_BCAST (0x3B): WACN 0xBEEEF, system id 0x1A3, control channel id 0x1 / number 0x234 */
    block.opcode = 0x3B;
    memcpy(block.payload, (const uint8_t[]){0x00, 0xBE, 0xEE, 0xF1, 0xA3, 0x12, 0x34, 0x00}, 8);
    if (p25_site_status(&block, &s) != 0x3B || s.wacn != 0xBEEEF || s.system_id != 0x1A3 ||
        s.channel_id != 0x1 || s.channel_number != 0x234) {
        printf("NET_STS_BCAST parsing failed: wacn %05lX syid %03X\n", (unsigned long)s.wacn, s.system_id);
        return 1;
    }

    /* Rejected: bad CRC, protected, vendor MFID, unknown opcode. */
    block.opcode = 0x3C;
    block.ok = 0;
    if (p25_site_status(&block, &s) != 0) {
        printf("site status: bad CRC accepted\n");
        return 1;
    }
    block.ok = 1;
    block.p = 1;
    if (p25_site_status(&block, &s) != 0) {
        printf("site status: protected block accepted\n");
        return 1;
    }
    block.p = 0;
    block.mfid = 0x90;
    if (p25_site_status(&block, &s) != 0) {
        printf("site status: vendor MFID accepted\n");
        return 1;
    }
    block.mfid = 0;
    block.opcode = 0x00;
    if (p25_site_status(&block, &s) != 0) {
        printf("site status: unknown opcode accepted\n");
        return 1;
    }

    printf("site status: RFSS/NET/ADJ decoded and the invalid blocks rejected\n");
    return 0;
}

/* The AMBTC packet CRC-32 (over the data blocks, poly 0x04C11DB7, init 0, no reflection, result inverted), as the
   test makes it into the last 4 octets of the last data block. */
static uint32_t ambtc_crc32_test(const uint8_t *data, int length)
{
    uint32_t crc = 0;
    for (int i = 0; i < length; i++) {
        crc ^= (uint32_t)data[i] << 24;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc << 1) ^ ((crc & 0x80000000) ? 0x04C11DB7 : 0);
        }
    }
    return crc ^ 0xFFFFFFFF;
}

/* AMBTC (Alternate Multi-Block Trunking Control): the status broadcasts arrive on a PDU. Only the header has a CCITT
   CRC (its ok); the format 0x17 / SAP 0x3D pick a trunking-control AMBTC, and the packet CRC-32 over the data blocks
   is checked, so a data packet or a damaged block whose byte 7 is 0x3A-0x3C is not taken for a site. */
static int check_ambtc(void)
{
    p25_site_status_t s;
    p25_tsbk header, data;

    memset(&header, 0, sizeof(header));
    header.ok = 1;
    /* ADJ_STS_BCAST: format 0x17 / SAP 0x3D, opcode 0x3C in byte 7, RFSS 2 / Site 0x14 in bytes 8/9, system 0x202 */
    memcpy(header.bytes, (const uint8_t[]){0x17, 0x3D, 0x00, 0x00, 0x32, 0x02, 0x91, 0x3C, 0x02, 0x14, 0x00, 0x00},
           12);

    memset(&data, 0, sizeof(data));
    /* the downlink channel id 2 / number 0x162 in data block 0's first octets, then the packet CRC-32 */
    data.bytes[0] = 0x21;
    data.bytes[1] = 0x62;
    uint32_t crc = ambtc_crc32_test(data.bytes, 8);
    data.bytes[8] = (uint8_t)(crc >> 24);
    data.bytes[9] = (uint8_t)(crc >> 16);
    data.bytes[10] = (uint8_t)(crc >> 8);
    data.bytes[11] = (uint8_t)crc;

    if (p25_ambtc_site(&header, &data, 1, &s) != 0x3C || s.rfss != 0x02 || s.site != 0x14 ||
        s.system_id != 0x202 || s.channel_id != 0x2 || s.channel_number != 0x162) {
        printf("AMBTC ADJ_STS_BCAST: rfss %u site %u sys %03X ch %u/%u\n", s.rfss, s.site, s.system_id,
               s.channel_id, s.channel_number);
        return 1;
    }

    /* RFSS_STS_BCAST (opcode 0x3A): RFSS / Site / channel in data block 0 */
    p25_tsbk rhdr, rdata;
    memset(&rhdr, 0, sizeof(rhdr));
    rhdr.ok = 1;
    memcpy(rhdr.bytes, (const uint8_t[]){0x17, 0x3D, 0x00, 0x00, 0x32, 0x02, 0x91, 0x3A, 0x00, 0x00, 0x00, 0x00}, 12);
    memset(&rdata, 0, sizeof(rdata));
    rdata.bytes[0] = 0x02; /* RFSS */
    rdata.bytes[1] = 0x16; /* Site */
    rdata.bytes[2] = 0x21; /* channel id 2 + number 0x162 high nibble */
    rdata.bytes[3] = 0x62;
    crc = ambtc_crc32_test(rdata.bytes, 8);
    rdata.bytes[8] = (uint8_t)(crc >> 24);
    rdata.bytes[9] = (uint8_t)(crc >> 16);
    rdata.bytes[10] = (uint8_t)(crc >> 8);
    rdata.bytes[11] = (uint8_t)crc;
    if (p25_ambtc_site(&rhdr, &rdata, 1, &s) != 0x3A || s.rfss != 0x02 || s.site != 0x16 ||
        s.channel_id != 0x2 || s.channel_number != 0x162) {
        printf("AMBTC RFSS_STS_BCAST: rfss %u site %u ch %u/%u\n", s.rfss, s.site, s.channel_id, s.channel_number);
        return 1;
    }

    /* NET_STS_BCAST (opcode 0x3B): WACN / channel in data block 0, the system id in the header */
    p25_tsbk nhdr = rhdr, ndata;
    nhdr.bytes[7] = 0x3B;
    memset(&ndata, 0, sizeof(ndata));
    memcpy(ndata.bytes, (const uint8_t[]){0xBE, 0xEE, 0xF0, 0x21, 0x62}, 5); /* WACN 0xBEEEF, channel 2 / 0x162 */
    crc = ambtc_crc32_test(ndata.bytes, 8);
    ndata.bytes[8] = (uint8_t)(crc >> 24);
    ndata.bytes[9] = (uint8_t)(crc >> 16);
    ndata.bytes[10] = (uint8_t)(crc >> 8);
    ndata.bytes[11] = (uint8_t)crc;
    if (p25_ambtc_site(&nhdr, &ndata, 1, &s) != 0x3B || s.wacn != 0xBEEEF || s.system_id != 0x202 ||
        s.channel_id != 0x2 || s.channel_number != 0x162) {
        printf("AMBTC NET_STS_BCAST: wacn %05lX sys %03X ch %u/%u\n", (unsigned long)s.wacn, s.system_id, s.channel_id,
               s.channel_number);
        return 1;
    }

    /* A bad header CRC, a wrong format / SAP, a vendor MFID, a bad packet CRC, or an unknown opcode are all rejected. */
    p25_tsbk bad = header;
    bad.ok = 0;
    if (p25_ambtc_site(&bad, &data, 1, &s) != 0) {
        printf("AMBTC: bad header CRC accepted\n");
        return 1;
    }
    bad = header;
    bad.bytes[0] = 0x03; /* a Response packet, not AMBTC */
    if (p25_ambtc_site(&bad, &data, 1, &s) != 0) {
        printf("AMBTC: non-AMBTC format accepted\n");
        return 1;
    }
    bad = header;
    bad.bytes[1] = 0x00; /* not SAP 0x3D */
    if (p25_ambtc_site(&bad, &data, 1, &s) != 0) {
        printf("AMBTC: wrong SAP accepted\n");
        return 1;
    }
    bad = header;
    bad.bytes[2] = 0x90; /* a vendor's opcode */
    if (p25_ambtc_site(&bad, &data, 1, &s) != 0) {
        printf("AMBTC: vendor MFID accepted\n");
        return 1;
    }
    p25_tsbk badd = data;
    badd.bytes[11] ^= 0xFF; /* the packet CRC broken */
    if (p25_ambtc_site(&header, &badd, 1, &s) != 0) {
        printf("AMBTC: bad packet CRC accepted\n");
        return 1;
    }
    p25_tsbk uhdr = header;
    uhdr.bytes[7] = 0x00; /* unknown opcode */
    if (p25_ambtc_site(&uhdr, &data, 1, &s) != 0) {
        printf("AMBTC: unknown opcode accepted\n");
        return 1;
    }

    printf("AMBTC: RFSS/NET/ADJ decoded, the invalid packets rejected\n");
    return 0;
}

/* Trunking signalling (e.g. ADJ_STS_BCAST) is sent on the control channel as PDU data blocks, not TSDU. A PDU is a
   header block (with a CCITT CRC) followed by Blocks To Follow data blocks (no per-block CRC; the packet ends with a
   CRC-32). The receiver reads the header, takes the count from its octet 6, and reads exactly that many data blocks,
   so a short PDU does not eat the next frame. */
static int check_pdu(void)
{
    uint8_t header[P25_TSBK_BYTES];
    uint8_t block[P25_TSBK_BYTES];
    uint8_t plain[32 + 2 * P25_TSBK_DIBITS];
    uint8_t air[400];
    int n = 0;

    /* A header: format AMBTC (0x17) / SAP trunking control (0x3D), Blocks To Follow 1 (octet 6), opcode 0x3C, RFSS 2 /
       Site 0x14. Its CCITT CRC is made by tsbk_crc(). */
    memset(header, 0, sizeof(header));
    header[0] = 0x17;
    header[1] = 0x3D;
    header[6] = 0x01; // Blocks To Follow: one data block
    header[7] = 0x3C; // opcode ADJ_STS_BCAST
    header[8] = 0x02; // RFSS
    header[9] = 0x14; // Site
    tsbk_crc(header);

    /* The data block: no per-block CRC and no LB; its last 4 octets are the packet CRC-32 over its first 8. */
    memset(block, 0, sizeof(block));
    block[0] = 0x21; // channel id 2 + number 0x162 high nibble
    block[1] = 0x62;
    uint32_t crc = ambtc_crc32_test(block, 8);
    block[8] = (uint8_t)(crc >> 24);
    block[9] = (uint8_t)(crc >> 16);
    block[10] = (uint8_t)(crc >> 8);
    block[11] = (uint8_t)crc;

    encode_tsbk_test_vector(header, plain + 32);
    encode_tsbk_test_vector(block, plain + 32 + P25_TSBK_DIBITS);
    put_dibit_bits(plain, 0, 32, p25_bch63_encode((uint16_t)((NAC << 4) | P25_DUID_PDU)) << 1);

    put_dibit_bits(air, 0, 24, P25_SYNC);
    n = 24;
    int next = 0, len = (int)sizeof(plain);
    while (next < len) {
        air[n] = (n % 36 == 35) ? 2 : plain[next++];
        n++;
    }
    if (n % 36 == 35) {
        air[n++] = 2;
    }
    n += p25_tx_tdu(air + n, NAC, 2);

    p25_rx rx;
    p25_rx_init(&rx, P25_NAC_ANY);
    int got_pdu = 0, got_tdu = 0, ntsbk = -1, ok = 0;
    for (int i = 0; i < n; i++) {
        int duid = p25_rx_dibit(&rx, air[i]);
        got_tdu |= got_pdu && (duid == P25_DUID_TDU);
        if (duid == P25_DUID_PDU && !got_pdu) {
            got_pdu = 1;
            ntsbk = rx.frame.ntsbk;
            /* the header is block 0, the data block is block 1; exactly the Blocks To Follow blocks are read */
            ok = (ntsbk == 2) && rx.frame.tsbk[0].ok && !memcmp(rx.frame.tsbk[1].bytes, block, sizeof(block));
        }
    }
    if (!got_pdu || ntsbk != 2 || !ok) {
        printf("PDU with a header + ADJ_STS_BCAST: got %d, %d blocks, data block %s\n", got_pdu, ntsbk,
               ok ? "ok" : "BAD");
        return 1;
    }
    if (!got_tdu) {
        printf("PDU: the TDU right after it lost\n");
        return 1;
    }
    printf("PDU (header + ADJ_STS_BCAST): both blocks read, the TDU after it received\n");
    return 0;
}

int main(void)
{
    int n = build();
    int fail = check_tsdu();
    fail |= check_tsdu_one_block();
    fail |= check_ldu_ready();
    fail |= check_hdu_gap();
    fail |= check_site_status();
    fail |= check_ambtc();
    fail |= check_pdu();
    printf("a call of %d dibits: HDU, %d x (LDU1, LDU2), TDULC\n", n, PAIRS);
    const double bers[] = {0, 0.005, 0.01, 0.02, 0.05};
    for (unsigned i = 0; i < sizeof(bers) / sizeof(bers[0]); i++) {
        result r = run(n, bers[i]);
        printf("BER %4.1f %%: units %2d (HDU %d, LDU %2d, TDULC %d), LC ok %2d of %d, ES ok %2d of %d, IMBE frames "
               "intact %3d of %d\n",
               bers[i] * 100, r.units, r.hdu, r.ldu, r.tdulc, r.lc_ok, PAIRS + 1, r.es_ok, PAIRS + 1, r.imbe_ok,
               PAIRS * 2 * 9);
        if (bers[i] == 0 && (r.units != 2 + 2 * PAIRS || r.lc_ok != PAIRS + 1 || r.es_ok != PAIRS + 1 ||
                             r.imbe_ok != PAIRS * 2 * 9)) {
            fail = 1;
        }
    }
    printf(fail ? "FAILED: the clean call is not decoded whole\n" : "the clean call is decoded whole\n");
    return fail;
}
