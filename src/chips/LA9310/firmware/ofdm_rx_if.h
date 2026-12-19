// SPDX-License-Identifier: BSD-3-Clause
// OFDM RX path: what the VSPA firmware (limesdr-micro-iqplayer-ofdm) and the host share. Plain C, no VSPA headers: the
// host (LimeSuiteNG) carries a copy of this file.
//
// The decimated Rx samples of each demodulated pipe (antenna) go to the host's time-domain stream from a ring the VSPA
// also demodulates from, in the stream's format and scale (I16: 16-bit full scale; I12: 12-bit), on the stream's
// timestamps. The host anchors one symbol timeline, common to the pipes (they share the stream's timestamps); for each
// symbol whose FFT window has arrived, the VSPA runs FFT-1024 (unitary, 16-bit) per pipe and DMAs one record per pipe to
// slot sym % host_ring_slots of that pipe's host ring, which starts at host_ring_addr + pipe * host_ring_slots *
// record_bytes:
//
//   record = [OFDM_BAND_OFFSET words, unused]
//            [FFT output: OFDM_BAND_WORDS words, SM16 I/Q (sign-magnitude, NOT converted; I in the low halfword), in
//             bit-reversed order: word i = bin bitrev10(i); before any phase compensation; unitary FFT of the
//             stream's samples. The host picks the band: bin (N - nbins/2 + j) % N for band bin j]
//            [trailer: ofdm_trailer_t, written last]
//   whole 128-byte lines; record_bytes and band_offset_words in ofdm_status_t.
//
// The host reads the trailer of slot sym % slots: sym there == wanted -> ready, < wanted -> not yet, > wanted -> lost.
#ifndef OFDM_RX_IF_H
#define OFDM_RX_IF_H

#include <stdint.h>

#define OFDM_N 1024
// ofdm_status_t::version: the host checks it before writing the config (older firmware has a shorter config)
// interface 3: ofdm_config_t::pipes and the per-pipe status at the end of ofdm_status_t (one record ring per pipe)
// interface 4: runs of lost symbols skipped without records, ofdm_status_t::pipe_skip_from_lo/pipe_skip_to_lo
#define OFDM_IF_VERSION 0x4F460004u // "OF", interface 4 (2: merged ring, stream scale, anchor_phase, full FFT records)
#define OFDM_MAX_PIPES 2 // per-pipe arrays of the status
#define OFDM_TRAILER_WORDS 8
#define OFDM_TRAILER_MAGIC 0x4D44464Fu // "OFDM"
#define OFDM_MAX_SYMBOLS_PER_GO 2 // symbols demodulated per GO event at most
#define OFDM_BAND_OFFSET 32 // first FFT output word in a record: line aligned, the FFT writes there
#define OFDM_BAND_WORDS OFDM_N // the whole FFT output, bit-reversed
#define OFDM_MAX_BINS 768 // 64 PRB

// Host-written (features map VSPA_MMAP_OFDM_CONFIG), read when MBOX_OPC_OFDM_START arrives
typedef struct ofdm_config_t {
    uint32_t nbins; // active bins, even, at most OFDM_MAX_BINS
    uint32_t cp_short; // CP length of normal symbols, in stream samples
    uint32_t cp_long; // CP length of the first symbol of every long_period symbols
    uint32_t long_period; // 7 << numerology: symbol k has the long CP when k % long_period == 0
    uint32_t window_backoff; // the FFT window starts this many samples before the end of the CP
    uint32_t host_ring_addr; // LA9310 (AXI) address of the host record ring
    uint32_t host_ring_slots; // power of 2
    uint32_t anchor_ts_lo, anchor_ts_hi; // stream timestamp of the CP start of symbol anchor_sym
    uint32_t anchor_sym_lo, anchor_sym_hi; // absolute symbol index
    uint32_t input_shift; // must be 0: the FFT input is the stream's samples (the stream's format sets their scale)
    uint32_t anchor_phase; // anchor_sym % long_period (the VSPA divides 64-bit numbers in software)
    uint32_t pipes; // Rx pipes to demodulate, 1 up to ofdm_status_t::pipes (0 means 1): pipes 0 .. pipes - 1
} ofdm_config_t;

// VSPA-written, host-readable (features map VSPA_MMAP_OFDM_STATUS)
typedef struct ofdm_status_t {
    uint32_t active;
    uint32_t record_bytes; // slot stride in the host ring
    uint32_t band_offset_words; // first FFT output word in a slot
    uint32_t next_sym_lo, next_sym_hi; // next symbol to demodulate, of the pipe furthest behind
    uint32_t next_ts_lo, next_ts_hi; // stream timestamp of its CP start
    uint32_t symbols_done; // all pipes
    uint32_t symbols_lost; // window not (or no longer) in the ring, all pipes
    uint32_t dma_waits; // output DMA still busy when the next record was ready (more than one pipe: it waits for a
                        // later GO event)
    uint32_t ring_gaps; // discontinuities in the pushed stream
    uint32_t shifts_applied;
    int32_t last_error; // lime_Result_* of the last refused command
    uint32_t version; // OFDM_IF_VERSION, set at firmware start
    // interface 3
    uint32_t pipes; // Rx pipes the firmware can demodulate (ofdm_config_t::pipes at most)
    uint32_t fft_deferrals; // FFTs moved to a later GO event: one FFT per GO event, the pipes take turns
    // per pipe, kept by the firmwares with more than one pipe (the totals above are pipe 0's otherwise)
    uint32_t pipe_next_sym_lo[OFDM_MAX_PIPES]; // next symbol (low word)
    uint32_t pipe_symbols_done[OFDM_MAX_PIPES];
    uint32_t pipe_symbols_lost[OFDM_MAX_PIPES];
    // Firmwares with more than one pipe skip runs of lost symbols at once, without records: the pipe's last skipped run
    // is [pipe_skip_from_lo, pipe_skip_to_lo), written before the pipe's next symbol moves past it.
    uint32_t pipe_skip_from_lo[OFDM_MAX_PIPES];
    uint32_t pipe_skip_to_lo[OFDM_MAX_PIPES];
} ofdm_status_t;

// Written last in every record
typedef struct ofdm_trailer_t {
    uint32_t magic;
    uint32_t sym_lo, sym_hi;
    uint32_t ts_lo, ts_hi; // stream timestamp of the symbol's CP start
    uint32_t flags; // OFDM_REC_*
    uint32_t nbins;
    uint32_t check; // ~sym_lo
} ofdm_trailer_t;

#define OFDM_REC_LOST (1u << 0) // the window was not in the ring: band is not valid

#endif
