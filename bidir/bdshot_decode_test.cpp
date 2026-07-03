// Host round-trip test for the bidir-DShot GCR decoder ported into
// AP_HAL_ESP32/RCOutput.cpp. Encodes a known eRPM word into the line waveform
// (as RMT symbol run-durations), then runs the ACTUAL decode logic (copied
// verbatim below) and checks it recovers the same word. If decode(encode(x))==x
// across the range, the decoder is self-consistent AND matches the betaflight
// reference (the decode is a faithful port), and the encoder is validated for
// reuse in the C3 ESC emulator.
#include <cstdio>
#include <cstdint>

// minimal stand-in matching esp-idf's rmt_symbol_word_t layout (decode reads
// duration0/duration1 only)
struct rmt_symbol_word_t { uint32_t duration0:15, level0:1, duration1:15, level1:1; };

#define BDSHOT_RX_SYMBOLS 48
#define BDSHOT_INVALID_ERPM 0xffffU

// ================= VERBATIM COPY of RCOutput::bdshot_decode_erpm =================
static uint32_t bdshot_decode_erpm(const void *symbols, uint32_t nsym, uint32_t bit_ticks)
{
    const rmt_symbol_word_t *sym = (const rmt_symbol_word_t *)symbols;
    if (bit_ticks == 0) {
        return BDSHOT_INVALID_ERPM;
    }
    if (nsym > BDSHOT_RX_SYMBOLS) {
        nsym = BDSHOT_RX_SYMBOLS;
    }
    uint32_t value = 0, bits = 0;
    bool ended = false;
    for (uint32_t i = 0; i < nsym && !ended; i++) {
        const uint16_t dur[2] = { (uint16_t)sym[i].duration0, (uint16_t)sym[i].duration1 };
        for (uint8_t k = 0; k < 2 && !ended; k++) {
            if (dur[k] == 0) { ended = true; break; }
            uint32_t len = ((uint32_t)dur[k] + bit_ticks / 2) / bit_ticks;
            if (len == 0) { len = 1; }
            if (len > 21U - bits) { len = 21U - bits; }
            value <<= len;
            value |= 1U << (len - 1);
            bits += len;
            if (bits >= 21U) { ended = true; }
        }
    }
    if (bits < 21U) {
        const uint32_t len = 21U - bits;
        value <<= len;
        value |= 1U << (len - 1);
        bits += len;
    }
    if (bits != 21U) {
        return BDSHOT_INVALID_ERPM;
    }
    static const uint32_t gcr[32] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 10, 11, 0, 13, 14, 15,
        0, 0, 2, 3, 0, 5, 6, 7, 0, 0, 8, 1, 0, 4, 12, 0 };
    uint32_t dv = gcr[value & 0x1fU];
    dv |= gcr[(value >> 5U)  & 0x1fU] << 4U;
    dv |= gcr[(value >> 10U) & 0x1fU] << 8U;
    dv |= gcr[(value >> 15U) & 0x1fU] << 12U;
    uint32_t csum = dv;
    csum ^= csum >> 8U;
    csum ^= csum >> 4U;
    if ((csum & 0xfU) != 0xfU) {
        return BDSHOT_INVALID_ERPM;
    }
    return dv >> 4U;
}
// ================================================================================

// standard bidir-DShot nibble->quintet GCR encode table (inverse of the decode table)
static const uint32_t enc[16] = {
    0x19,0x1B,0x12,0x13,0x1D,0x15,0x16,0x17,0x1A,0x09,0x0A,0x0B,0x1E,0x0D,0x0E,0x0F };

// encode a 12-bit eRPM word into RMT symbol run-durations (mirror of the decode).
// returns number of symbols written.
static uint32_t encode_erpm(uint32_t erpmword, uint32_t bit_ticks, rmt_symbol_word_t *out)
{
    // 1) 16-bit decodedValue = (erpmword<<4)|crc, crc chosen so the folded xor == 0xf
    uint32_t crc = 0;
    for (uint32_t c = 0; c < 16; c++) {
        uint32_t dv = (erpmword << 4) | c;
        uint32_t f = dv; f ^= f >> 8; f ^= f >> 4;
        if ((f & 0xf) == 0xf) { crc = c; break; }
    }
    uint32_t dv = (erpmword << 4) | crc;

    // 2) 4 nibbles -> 4 quintets -> 20-bit GCR value G
    uint32_t G = enc[dv & 0xf]
               | (enc[(dv >> 4) & 0xf] << 5)
               | (enc[(dv >> 8) & 0xf] << 10)
               | (enc[(dv >> 12) & 0xf] << 15);

    // 3) the reconstructed 21-bit value has a leading run-start at bit 20
    uint32_t value21 = (1u << 20) | G;

    // 4) run lengths = gaps between set bits (bit20 down to bit0), last run to bit0
    uint32_t runs[32]; uint32_t nr = 0; int prev = 21; // one past the top
    for (int b = 20; b >= 0; b--) {
        if (value21 & (1u << b)) {
            if (prev != 21) { runs[nr++] = prev - b; }
            prev = b;
        }
    }
    runs[nr++] = prev - (-1); // final run down to bit 0 inclusive

    // 5) emit runs as alternating durations packed into symbols (dur0 then dur1)
    uint32_t nsym = 0; uint32_t k = 0;
    for (uint32_t r = 0; r < nr; r++) {
        uint32_t d = runs[r] * bit_ticks;
        if (k == 0) { out[nsym].duration0 = d; out[nsym].level0 = 0; k = 1; }
        else        { out[nsym].duration1 = d; out[nsym].level1 = 1; k = 0; nsym++; }
    }
    if (k == 1) { out[nsym].duration1 = 0; out[nsym].level1 = 1; nsym++; } // pad + end marker
    return nsym;
}

int main()
{
    const uint32_t bit_ticks = 107; // DShot600 telem: 80MHz / 750000
    int pass = 0, fail = 0;
    // sweep all 12-bit eRPM words
    for (uint32_t w = 0; w < 4096; w++) {
        rmt_symbol_word_t buf[48] = {};
        uint32_t n = encode_erpm(w, bit_ticks, buf);
        uint32_t got = bdshot_decode_erpm(buf, n, bit_ticks);
        if (got == w) { pass++; }
        else {
            if (fail < 8) printf("MISMATCH w=0x%03x -> got 0x%03x (nsym=%u)\n", w, got, n);
            fail++;
        }
    }
    printf("\nround-trip over 4096 eRPM words @bit_ticks=%u: PASS=%d FAIL=%d\n", bit_ticks, pass, fail);

    // dump the GCR waveform for a chosen eRPM word so the C3 emulator can replay it.
    // word 100: mant=100, expo=0 -> period=100 -> eRPM = (600000+50)/100 = 6000.
    uint32_t w = 100;
    rmt_symbol_word_t buf[48] = {};
    uint32_t nsym = encode_erpm(w, bit_ticks, buf);
    uint32_t back = bdshot_decode_erpm(buf, nsym, bit_ticks);
    uint32_t period = (w & 0x1ff) << ((w >> 9) & 7);
    uint32_t erpm = (600000u + period/2)/period;
    printf("\n// C3 emulator reply for eRPM word %u -> decodes to %u, stored eRPM=%u (get_erpm)\n", w, back, erpm);
    printf("// %u symbols (duration0/level0, duration1/level1) @bit_ticks=%u:\n", nsym, bit_ticks);
    printf("static const rmt_symbol_word_t GCR_REPLY[] = {\n");
    for (uint32_t i = 0; i < nsym; i++) {
        printf("    {.duration0=%u,.level0=%u,.duration1=%u,.level1=%u},\n",
               buf[i].duration0, buf[i].level0, buf[i].duration1, buf[i].level1);
    }
    printf("};\n");
    return fail ? 1 : 0;
}
