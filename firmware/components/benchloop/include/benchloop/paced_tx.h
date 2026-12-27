// Text onto UART0 without ever waiting inside the UART driver (#297).
//
// WHY. uart_write_bytes() holds the driver's TX lock for the whole of one write
// and SPINS while its 512 B ring is full. The link task's beacon waits for that
// lock, which lifts the writer (housekeeping) to the link task's priority, 5.
// FreeRTOS takes an inherited priority back only when the task holds no mutex
// at all (tasks.c xTaskPriorityDisinherit), and a CLI line runs with the bench
// lock held. So a long print inside a line went on spinning at 5, line after
// line: `help` kept the link task from its command frames and operator stops,
// and the IMU sampler (4) from the CPU, for ~0.3 s.
//
// So the text goes out in pieces, and before each piece the writer SLEEPS until
// the driver can take it, and a beacon behind it, at once. Then neither task
// ever spins in the driver, whatever priority the writer has been lifted to.
//
// No ESP-IDF here: firmware/host/test_benchloop.cpp runs it against every state
// of the driver's ring.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace benchloop {

// The largest piece, and the uart_get_tx_buffer_free_size() to wait for before
// writing one. They hold for a 512 B TX buffer and a beacon of up to 75 B.
//
// The reported size is NOT what the driver can take without a wait: the ring is
// no-split, so a write that does not fit before its end starts again at the
// front and the end is lost. An EMPTY ring reports 484 and may take only 240.
// What 228 does guarantee, in every state: 64 B and then 75 B, each with its
// descriptor and headers. 228 is also the most the driver reports for one free
// stretch, however long, so a larger figure would wait for a nearly empty ring.
inline constexpr size_t kTxPiece = 64;
inline constexpr size_t kTxRoom = 228;
// kTxRoom does not cover a third write. A second frame behind the beacon (the leg
// odometry's 32 B pose, LEG_ODOM=1 images) goes out only at this room or more, and
// is left out until the next beacon otherwise: then it fits, and so does a piece
// whose room was read before the two frames. An empty ring still has it after a beacon.
inline constexpr size_t kTxRoomFrame2 = 172;
// A full buffer is on the wire in ~45 ms. No room for this long: the UART has
// stopped sending.
inline constexpr uint32_t kTxStuckMs = 200;

// Port: size_t room()                     what the driver reports as free
//       void write(const char*, size_t)   one driver write
//       void sleepMs()                    sleeps 1 ms (a FreeRTOS tick)
// One task only.
template <class Port>
class PacedTx {
  public:
    explicit PacedTx(Port port = Port()) : port_(port) {}

    // A piece ends at a line's end, or after kTxPiece bytes. When the UART has
    // stopped sending, the rest of the text is dropped, and so is what follows
    // (without another wait) until there is room again: the caller may hold
    // the bench lock, so it never waits without a bound.
    void say(const char* s) {
        while (*s != '\0') {
            if (!waitForRoom()) return;
            size_t n = 0;
            while (n < kTxPiece && s[n] != '\0') {
                if (s[n++] == '\n') break;
            }
            port_.write(s, n);
            s += n;
        }
    }

  private:
    bool waitForRoom() {
        uint32_t waited = 0;
        while (port_.room() < kTxRoom) {
            if (stuck_ || waited >= kTxStuckMs) {
                stuck_ = true;
                return false;
            }
            port_.sleepMs();
            ++waited;
        }
        stuck_ = false;
        return true;
    }

    Port port_;
    bool stuck_ = false;
};

}  // namespace benchloop
