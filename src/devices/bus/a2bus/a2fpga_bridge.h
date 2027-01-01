#ifndef A2FPGA_BRIDGE_H
#define A2FPGA_BRIDGE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// A2FPGA Co-Simulation Bridge C ABI
//
// Connects a Verilated A2FPGA board model (A2N20v2 / GW2AR-18) to an
// Apple II / IIgs emulator (e.g. MAME a2bus) AND/OR a live HDMI viewer window.
//
// Two transports are provided using the same data structures:
//   1. In-process shared library (liba2fpga_bridge.so)
//   2. Multi-client TCP socket RPC (a2fpga_cosim_server + a2fpga_bridge_client.c)

typedef enum {
    A2FPGA_TIMING_LOCKSTEP     = 0, // Every bus cycle runs synchronously to completion
    A2FPGA_TIMING_BOUNDED_SKEW = 1  // Writes batched up to max_skew_14m_ticks; flushed on read/sync
} a2fpga_timing_mode_t;

typedef struct {
    uint64_t ticks_14m;  // Host timestamp in 14.318181 MHz master clock ticks
    uint16_t addr;       // 16-bit Apple II / IIgs slow-bus address
    uint8_t  data;       // Host write byte (ignored on read)
    uint8_t  rw_n;       // 1 = read, 0 = write
    uint8_t  m2sel_n;    // 0 = selected slow-bus Mega II cycle, 1 = fast/unselected
    uint8_t  m2b0;       // Bank bit: 0 = $00/$E0, 1 = $01/$E1
    uint8_t  dma_n;      // 1 = normal, 0 = /DMA active
    uint8_t  rdy_n;      // 1 = ready, 0 = /RDY wait
    uint8_t  reset_n;    // 1 = running, 0 = /RES asserted
    uint8_t  slot_num;   // Slot number (1..7, default 7)
} a2fpga_bus_cycle_t;

typedef struct {
    uint8_t  data;           // Card read byte (valid when driven != 0)
    uint8_t  driven;         // 1 if card drove D[7:0] during PHI0
    uint8_t  irq_n;          // 0 if card asserts /IRQ
    uint8_t  nmi_n;          // 0 if card asserts /NMI
    uint8_t  inh_n;          // 0 if card asserts /INH
    uint8_t  rdy_n;          // 0 if card requests /RDY wait
    uint8_t  dma_req_n;      // 0 if card requests /DMA
    uint8_t  _pad;
    uint64_t end_ticks_14m;  // Simulator timestamp after cycle
} a2fpga_bus_result_t;

typedef struct {
    uint32_t frame_seq;  // Monotonic frame counter (increments every VSYNC)
    uint16_t width;      // Active HDMI width (720)
    uint16_t height;     // Active HDMI height (480)
    uint8_t  changed;    // 1 if RGB payload follows (frame_seq != last_seen_seq)
    uint8_t  tmds_mode;  // 1 if decoded from physical 270MHz TMDS pins, 0 if 27MHz pixel stream
    uint16_t _pad;
} a2fpga_frame_header_t;

typedef struct a2fpga_handle a2fpga_handle_t;

// --- In-process shared library API (liba2fpga_bridge.so) ---
a2fpga_handle_t* a2fpga_create(const char* work_dir, uint8_t dip_switches_n);
a2fpga_handle_t* a2fpga_create_ex(const char* work_dir, uint8_t dip_switches_n, int full_tmds);
void             a2fpga_destroy(a2fpga_handle_t* h);
void             a2fpga_reset(a2fpga_handle_t* h, int reset_cycles);
void             a2fpga_set_timing_mode(a2fpga_handle_t* h, a2fpga_timing_mode_t mode, uint32_t max_skew_14m_ticks);
int              a2fpga_bus_cycle(a2fpga_handle_t* h, const a2fpga_bus_cycle_t* cyc, a2fpga_bus_result_t* out);
int              a2fpga_sync(a2fpga_handle_t* h, uint64_t target_ticks_14m, a2fpga_bus_result_t* out);
int              a2fpga_get_frame_rgb(a2fpga_handle_t* h, uint8_t* rgb_out, int* width, int* height);
uint32_t         a2fpga_get_frame_seq(a2fpga_handle_t* h);
int              a2fpga_is_tmds_mode(a2fpga_handle_t* h);

// --- TCP socket client API (a2fpga_bridge_client.c) ---
#define A2FPGA_DEFAULT_PORT  19860
#define A2FPGA_CMD_RESET     1
#define A2FPGA_CMD_CYCLE     2
#define A2FPGA_CMD_SYNC      3
#define A2FPGA_CMD_SETMODE   4
#define A2FPGA_CMD_PING      5
#define A2FPGA_CMD_GET_FRAME 6

typedef struct a2fpga_client a2fpga_client_t;

a2fpga_client_t* a2fpga_client_connect(const char* host, uint16_t port);
void             a2fpga_client_close(a2fpga_client_t* c);
int              a2fpga_client_reset(a2fpga_client_t* c, int reset_cycles);
int              a2fpga_client_set_mode(a2fpga_client_t* c, a2fpga_timing_mode_t mode, uint32_t max_skew_14m_ticks);
int              a2fpga_client_bus_cycle(a2fpga_client_t* c, const a2fpga_bus_cycle_t* cyc, a2fpga_bus_result_t* out);
int              a2fpga_client_sync(a2fpga_client_t* c, uint64_t target_ticks_14m, a2fpga_bus_result_t* out);
// Fetches the latest 720x480 RGB24 HDMI frame if frame_seq != last_seen_seq.
// Returns 1 if a new frame was copied to rgb_out, 0 if unchanged, -1 on error.
int              a2fpga_client_get_frame(a2fpga_client_t* c, uint32_t last_seen_seq,
                                         a2fpga_frame_header_t* hdr_out, uint8_t* rgb_out, size_t rgb_cap);

#ifdef __cplusplus
}
#endif

#endif // A2FPGA_BRIDGE_H
