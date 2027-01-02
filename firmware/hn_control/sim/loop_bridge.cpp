// SPDX-License-Identifier: Apache-2.0
// M23 SIM only. One controller per process. Python owns the physics clock and
// the remote ends of the four simulated buses. No ROS node, sockets or HAL.
#include "hn_board.h"
#include "sim_safety.h"
#include "hn_support_evidence.h"
#include "hn_device_protocol/telemetry.hpp"
#include "stop_bridge.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
using namespace hn_device_protocol;

template<typename T>
T number(std::istream &in) {
  std::string word;
  T value{};
  if (in >> word) {
    const auto end = word.data() + word.size();
    const auto parsed = std::from_chars(word.data(), end, value);
    if (parsed.ec == std::errc{} && parsed.ptr == end) return value;
  }
  throw std::invalid_argument("number");
}

void end_of_request(std::istream &in) {
  if (!(in >> std::ws).eof()) throw std::invalid_argument("trailing input");
}

template<std::size_t N>
void hex(const uint8_t (&bytes)[N]) {
  constexpr char digits[] = "0123456789abcdef";
  std::cout << '"';
  for (auto b : bytes) std::cout << digits[b >> 4] << digits[b & 15];
  std::cout << '"';
}

void payloads(const hn_frame *frames, unsigned count) {
  std::cout << ",\"if12\":[";
  for (unsigned i = 0; i < count; ++i) {
    if (i) std::cout << ',';
    hex(frames[i].data);
  }
  std::cout << ']';
}

class Bridge {
public:
  Bridge(uint8_t board, bool restart, uint32_t host, uint32_t mcu, uint32_t generation)
  : profile_(profile(board)), id_{board, profile_.config, host, mcu, generation},
    host_(profile_, id_), restart_(restart) {}

  void run(std::istream &in) {
    std::string op;
    in >> op;
    std::cout << '{';
    bool ok = false;
    try {
      const auto us = number<uint64_t>(in);
      if (op == "boot") {
        end_of_request(in);
        ok = us <= UINT32_MAX && hn_board_boot(&board_, id_, us);
        if (ok) {
          // The virtual plant starts with known, healthy local inputs. This
          // fixture is the sole source of both observations, including at boot.
          hn_sim_supply(&board_, us);
          ok = hn_board_inputs_valid(&board_, us);
          powered_ = safety_observed_ = true;
          board_.bus_off_brake_only = true;  // M29 baseline until "supply".
          next_service_ = us + HN_SERVICE_US;
        }
      } else if (c_.rx.identity.generation != id_.generation) {
        throw std::invalid_argument("boot required");
      } else if (restart_ && op == "arm") {
        const auto host = number<uint32_t>(in);
        const auto mcu = number<uint32_t>(in);
        const auto generation = number<uint32_t>(in);
        end_of_request(in);
        service_until(us);
        ok = host == id_.host_boot && mcu == id_.mcu_boot && generation == id_.generation &&
             hn_board_arm(&board_, true, us);
      } else if (restart_ && op == "inject") {
        ok = inject(in, us);
      } else if (op == "begin" || op == "cut") {
        ok = command(in, us, op == "cut");
      } else if (op == "reply") {
        ok = reply(in, us);
      } else if (op == "host_stop") {
        const auto confirmed = number<uint32_t>(in);
        end_of_request(in);
        service_until(us);
        hn_fdcan_packet packet{{}, HN_FDCAN_DLC, true, false, false};
        const bool emitted = !frozen_ && encode_handover(profile_, id_, confirmed, packet.frame) == Error::Ok;
        ok = emitted && hn_board_push(&board_, &packet, us, us) == HN_FDCAN_HANDOVER;
        std::cout << "\"local_active\":" << board_.support.active
                  << ",\"inhibited\":" << runtime_.inhibited;
        payloads(&packet.frame, emitted ? 1 : 0);
        std::cout << ',';
      } else if (op == "assess") {
        ok = observer_.assess(in, us, c_);
      } else {
        end_of_request(in);
        service_until(us);
        if (op == "send" || op == "brake") ok = send(us, op == "brake");
        else if (op == "partial" || op == "protect") {
          hn_board_watch(&board_, us);
          ok = op == "partial" ? !frozen_ : send(us, true, false, true);
          const auto p = hn_board_partial(&board_);
          std::cout << "\"affected\":" << p.affected << ",\"motor_errors\":" << p.motor_errors
                    << ",\"brake_timeout\":" << p.brake_timeout << ",\"brake_valid\":" << p.brake_valid
                    << ",\"silent_legs\":" << +p.silent_legs << ",\"complete\":" << p.complete
                    << ",\"catch_requested\":" << p.catch_requested << ",\"requested_us\":" << p.requested_us
                    << ",\"inhibited\":" << runtime_.inhibited << ',';
        } else if (op == "report") ok = !frozen_ && report(us);
        else if (op == "evidence") {
          hn_board_watch(&board_, us);
          const auto e = hn_support_assess(&board_, board_.now_us);
          ok = !frozen_;
          std::cout << "\"motion_state\":" << e.state << ",\"fresh_axes\":" << e.fresh_axes
                    << ",\"fault_axes\":" << e.fault_axes << ",\"support_confirmed\":" << e.support_confirmed
                    << ",\"restart_allowed\":" << e.restart_allowed << ",\"local_active\":" << board_.support.active
                    << ",\"completed\":" << board_.support.completed
                    << ",\"inhibited\":" << runtime_.inhibited << ",\"catch_requested\":" << board_.catch_requested
                    << ",\"requested_us\":" << board_.requested_us << ',';
        } else if (op == "supply_lost") {
          powered_ = false;  // Sensor silence. The board must detect expiry itself.
          ok = true;
        } else if (op == "safety_lost") {
          safety_observed_ = false;
          ok = true;
        } else if (op == "estop" || op == "contactor_open") {
          const auto missing = op == "estop" ? HN_ESTOP_CLEAR : HN_CONTACTOR_CLOSED;
          hn_board_safety(&board_, HN_SAFETY_ALL & ~missing, us);
          ok = runtime_.inhibited;
        } else if (op == "supply" || op == "rail_down") {
          // Independent, simulated local rail observation. Never infer it
          // from a CAN heartbeat, a motor acknowledgment or the stop oracle.
          powered_ = op == "supply";
          hn_board_power(&board_, powered_, us);
          ok = powered_ ? hn_board_inputs_valid(&board_, us) && !runtime_.inhibited : runtime_.inhibited;
          if (ok && powered_) board_.bus_off_brake_only = false;
        } else if (op == "support") {
          ok = send(us, false, true);
          const auto &s = board_.support;
          std::cout << "\"local_active\":" << s.active << ",\"phase\":" << s.phase
                    << ",\"local_detail\":" << s.detail << ",\"local_slot\":" << +s.failed_slot
                    << ",\"timeout_mask\":" << s.timeout_mask << ",\"inhibited\":" << runtime_.inhibited
                    << ",\"completed\":" << s.completed << ",\"local_seq\":" << s.round.seq
                    << ",\"local_sent\":" << s.round.sent << ",\"local_answered\":" << s.round.answered << ',';
        }
        else if (op == "bus_off" || op == "dma_error") {
          // Inject after all four hip commands have left the shift registers.
          // A single transient RX DMA error leaves the bus usable after purge.
          if (board_.uart[3].phase == HN_UART_RX && c_.busy && c_.motion.sent == 0x249) {
            if (op == "bus_off") {
              hn_board_can_error(&board_, HN_FDCAN_BUS_OFF, us);
              ok = board_.can.fault == HN_FDCAN_BUS_OFF;
            } else {
              ok = hn_board_irq(&board_, port(3), tickets_[9], HN_UART_ERROR, us) == HN_UART_FAULT;
            }
            ok = ok && c_.stop == HN_IO_FAULT && !runtime_.armed;
          }
          unsigned active = 0;
          for (const auto &u : board_.uart) active += u.de || u.phase != HN_UART_IDLE;
          std::cout << "\"can_fault\":" << board_.can.fault << ",\"active_ports\":" << active << ',';
        } else if (op == "interlock" || op == "release") {
          hn_board_interlock(&board_, op == "interlock", us);
          // A subsequent interlock inhibits without replacing the first cause.
          ok = runtime_.inhibited && c_.interlocked == (op == "interlock");
        } else if (op == "freeze") {
          // Test injection only. The independent timer still runs.
          ok = !frozen_ && c_.stop == HN_RUN && runtime_.armed;
          if (ok) frozen_ = true;
        } else if (op == "wake") {
          // Resume diagnostics only after the independent inhibit. The late
          // service must not earn a feed or restore motion authority.
          ok = frozen_ && runtime_.watchdog && !hn_board_service(&board_, us);
          if (ok) frozen_ = false;
        } else if (op == "tick") {
          hn_board_watch(&board_, us);
          ok = c_.now_us == us;
        } else throw std::invalid_argument("unknown request");
      }
      // In-memory transport has no outstanding hardware FIFO after cancellation.
      // Record an explicit completion, never a second automatic authorization.
      for (unsigned leg = 0; leg < HN_LEGS && !runtime_.inhibited; ++leg) {
        const auto &bus = runtime_.bus[leg];
        if (bus.draining && !bus.flushed && !hn_board_flushed(&board_, port(leg), us))
          throw std::runtime_error("purge completion");
      }
      if (frozen_ || runtime_.watchdog)
        std::cout << "\"watchdog\":" << runtime_.watchdog << ",\"tripped_us\":" << runtime_.tripped_us
                  << ",\"serviced_us\":" << runtime_.serviced_us << ',';
    } catch (const std::invalid_argument &) {
      // Parse a complete line before touching the controller.
      std::cout << "\"error\":\"invalid request\",";
    }
    // Older SIM traces have no cancelled transfers. Omit their zero mask.
    if (restart_) std::cout << "\"armed\":" << runtime_.armed << ',';
    if (c_.brake_cancelled) std::cout << "\"brake_cancelled\":" << c_.brake_cancelled << ',';
    std::cout << "\"ok\":" << ok << ",\"stop\":" << c_.stop
              << ",\"confirmed\":" << c_.confirmed << ",\"accepted\":" << c_.rx.accepted
              << ",\"sent\":" << c_.motion.sent << ",\"answered\":" << c_.motion.answered
              << ",\"failed_slot\":" << +c_.failed_slot << ",\"brake_sent\":" << c_.brake.sent
              << ",\"brake_answered\":" << c_.brake.answered << ",\"brake_failed\":" << c_.brake_failed
              << ",\"detail\":" << c_.detail << "}\n" << std::flush;
  }

private:
  hn_uart_id port(unsigned leg) const { return hn_uart_route(id_, leg); }

  void service_until(uint64_t us) {
    if (us < board_.now_us || us / 1000 > UINT32_MAX) {
      hn_board_interlock(&board_, true, board_.now_us);
      throw std::invalid_argument("clock");
    }
    // Interleave virtual DMA and shift-register interrupts with foreground
    // service. Each descriptor can be cancelled before the next transition.
    for (;;) {
      uint64_t next = frozen_ || runtime_.watchdog ? UINT64_MAX : next_service_;
      unsigned channel = HN_LEGS;
      for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        const auto &u = board_.uart[leg];
        if (u.phase != HN_UART_TX && u.phase != HN_UART_WAIT_TC) continue;
        const auto due = u.sent_us + (u.phase == HN_UART_TX ? HN_UART_DMA_US : HN_UART_TC_US);
        if (due < next) {
          next = due;
          channel = leg;
        }
      }
      if (next > us) break;
      if (channel != HN_LEGS) {
        const auto &u = board_.uart[channel];
        const auto irq = u.phase == HN_UART_TX ? HN_UART_DMA_DONE : HN_UART_TC;
        if (hn_board_irq(&board_, port(channel), u.tx.ticket, irq, next) != HN_UART_OK)
          throw std::runtime_error("UART transfer");
        continue;
      }
      if (!hn_board_service(&board_, next)) throw std::runtime_error("foreground");
      if (powered_) hn_board_power(&board_, true, next);
      if (safety_observed_) hn_board_safety(&board_, HN_SAFETY_ALL, next);
      if (!restart_ && !startup_checked_) {
        startup_checked_ = true;
        if (!runtime_.halted && !hn_board_arm(&board_, true, next))
          throw std::runtime_error("startup");
      }
      next_service_ += HN_SERVICE_US;
    }
    if (frozen_ || runtime_.watchdog) hn_board_watch(&board_, us);
  }

  // SIM-only delayed transport. Preserve the captured identity, sequence,
  // original deadline and CRC. Never encode the payload in the new session.
  bool inject(std::istream &in, uint64_t us) {
    hn_frame frames[HN_LEGS]{};
    for (unsigned i = 0; i < HN_LEGS; ++i) {
      std::string text;
      if (!(in >> text) || text.size() != HN_LEN * 2) throw std::invalid_argument("frame");
      auto &frame = frames[i];
      frame.id = HN_FDCAN_COMMAND + i;
      frame.len = HN_LEN;
      for (unsigned j = 0; j < HN_LEN; ++j) {
        const char *p = text.data() + 2*j;
        const auto parsed = std::from_chars(p, p + 2, frame.data[j], 16);
        if (parsed.ec != std::errc{} || parsed.ptr != p + 2) throw std::invalid_argument("hex");
      }
      hn_message message{};
      if (!hn_decode(&frame, &message) || message.kind != HN_CMD)
        throw std::invalid_argument("command");
    }
    end_of_request(in);
    service_until(us);
    if (frozen_) return false;
    for (const auto &frame : frames) {
      const hn_fdcan_packet packet{frame, HN_FDCAN_DLC, true, false, false};
      if (hn_board_push(&board_, &packet, us, us) != HN_FDCAN_QUEUED) return false;
    }
    const auto result = hn_board_process(&board_, us);
    std::cout << "\"session_rejected\":" << (result == HN_SESSION) << ',';
    return result == HN_OK && hn_board_begin(&board_, us);
  }

  bool command(std::istream &in, uint64_t us, bool cut) {
    Command cmd;
    cmd.mode = cut ? Command::MODE_CUT : Command::MODE_ACTIVE;
    const auto seq = cut ? last_seq_ + 1 : number<uint32_t>(in);
    const auto issued = cut ? us : number<uint64_t>(in);
    const auto expires = cut ? us : number<uint64_t>(in);
    if (!cut) {
      auto &t = cmd.targets;
      for (const auto &axis : profile_.axes) {
        const auto q = number<float>(in);
        if (!std::isfinite(q)) throw std::invalid_argument("angle");
        t.name.push_back(axis.name);
        t.position.push_back(q);
        t.velocity.push_back(0.f);
        t.effort.push_back(0.f);
        t.kp.push_back(25.f);
        t.kd.push_back(.5f);
      }
    }
    end_of_request(in);
    service_until(us);
    hn_board_watch(&board_, us);
    const auto now = us / 1000;
    const auto beacon = host_.beacon();
    // Host and MCU share the SIM epoch. Both endpoints are floored separately
    // so conversion to milliseconds cannot extend the original grant.
    const bool authorized = seq > last_seq_ && seq < std::numeric_limits<uint32_t>::max() &&
        !c_.busy && beacon && reported_ && issued <= us && us < expires && expires - issued <= 80000 &&
        (!last_seq_ || (host_.complete(now, 40) && host_.status().applied == last_seq_));
    Batch batch;
    unsigned count = 0;
    bool accepted = false;
    const bool priority_cut = cut && board_.support.active && c_.stop == HN_HOST_STOP;
    if (!frozen_ && (c_.stop == HN_RUN || priority_cut) && (cut || authorized)) {
      Timing timing{};
      if (!cut) timing = Timing{issued / 1000, uint32_t(expires / 1000 - issued / 1000), now, *beacon};
      if (encode_command(profile_, id_, seq, cmd, timing, batch) == Error::Ok) {
        last_seq_ = seq;
        reported_ = false;
        accepted = true;
        for (unsigned i = 0; i < batch.count; ++i) {
          ++count;
          const hn_fdcan_packet packet{batch.frames[i], HN_FDCAN_DLC, true, false, false};
          if (hn_board_push(&board_, &packet, us, us) != (cut ? HN_FDCAN_STOP : HN_FDCAN_QUEUED)) {
            accepted = false;
            break;
          }
        }
      }
    }
    std::cout << "\"deadline_ms\":" << batch.deadline_ms;
    payloads(batch.frames.data(), count);
    std::cout << ',';
    return accepted && (cut ? (priority_cut ? !board_.support.active : c_.stop == HN_CUT) :
                         hn_board_process(&board_, us) == HN_OK && hn_board_begin(&board_, us));
  }

  bool send(uint64_t us, bool brake, bool support = false, bool protect = false) {
    std::cout << "\"tx\":{";
    bool any = false;
    hn_transmission lanes[HN_LEGS]{};
    const unsigned ready = protect && !frozen_ ? hn_board_protect(&board_, us, lanes) : 0;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      auto &tx = lanes[leg];
      if (frozen_) continue;
      const bool sent = protect ? (ready & (1u << leg)) != 0
                          : support ? hn_board_support_take(&board_, port(leg), us, &tx)
                                : hn_board_take(&board_, port(leg), brake, us, &tx);
      if (!sent) continue;
      const auto i = tx.ticket.slot;
      if (i >= HN_AXES || i / 3 != leg || profile_.axes[i].bus != tx.bus)
        throw std::runtime_error("unexpected bus mapping");
      tickets_[i] = tx.ticket;
      if (any) std::cout << ',';
      std::cout << '"' << +i << "\":";
      hex(tx.bytes);
      any = true;
    }
    std::cout << "},";
    return any;
  }

  bool reply(std::istream &in, uint64_t us) {
    const auto i = number<unsigned>(in);
    std::string text;
    if (!(in >> text) || i >= HN_AXES || text.size() % 2 || text.size() > HN_LEN * 2)
      throw std::invalid_argument("reply");
    end_of_request(in);
    uint8_t bytes[HN_LEN]{};
    for (std::size_t offset = 0; offset < text.size(); offset += 2) {
      const char *p = text.data() + offset;
      const auto result = std::from_chars(p, p + 2, bytes[offset / 2], 16);
      if (result.ec != std::errc{} || result.ptr != p + 2) throw std::invalid_argument("hex");
    }
    // Local callback tickets do not add any bytes to the GO protocol.
    service_until(us);
    return !frozen_ && hn_board_rx(&board_, port(i / 3), tickets_[i], us, bytes, text.size() / 2,
                                   true, false, us) == HN_SERIAL_COMPLETE;
  }

  bool report(uint64_t us) {
    hn_frame frames[1 + HN_LEGS]{};
    const auto now = us / 1000;
    const bool have = hn_board_stage(&board_, ++reports_, us) && hn_board_deliver(&board_, frames, us);
    reported_ = have;
    if (have) {
      for (const auto &f : frames) {
        const bool advanced = host_.ingest(f, now);
        reported_ = reported_ && advanced;  // Still ingest every withdrawal in this tick.
      }
    }
    const auto &s = host_.status();
    const bool valid = reported_ && host_.complete(now, 40) && s.applied == c_.confirmed &&
                       c_.confirmed == last_seq_ && c_.stop == HN_RUN;
    std::cout << "\"valid\":" << valid << ",\"sample_ms\":" << host_.legs()[0].stamp.mcu_ms
              << ",\"applied\":" << s.applied << ",\"faults\":" << host_.hazards().device_faults
              << ",\"rejection\":" << +s.rejection;
    auto values = [&](const char *key, double Joint::*field) {
      std::cout << ",\"" << key << "\":[";
      for (unsigned i = 0; i < HN_AXES; ++i) {
        if (i) std::cout << ',';
        std::cout << (valid ? host_.legs()[i / 3].joints[i % 3].*field : 0.);
      }
      std::cout << ']';
    };
    values("q", &Joint::position);
    values("dq", &Joint::velocity);
    values("tau", &Joint::effort);
    payloads(frames, have ? HN_LEGS + 1 : 0);
    std::cout << ',';
    return reported_;
  }

  const Profile profile_;
  const hn_identity id_;
  Telemetry host_;
  const bool restart_;
  hn_board board_{};
  hn_runtime &runtime_ = board_.runtime;
  hn_control &c_ = runtime_.control;
  uint64_t next_service_{};
  bool startup_checked_{}, frozen_{}, powered_{}, safety_observed_{};
  M231Observer observer_;
  std::array<hn_ticket, HN_AXES> tickets_{};
  uint32_t last_seq_{}, reports_{};
  bool reported_{};
};
}  // namespace

int main(int argc, char **argv) {
  try {
    const bool restart = argc == 6 && std::string(argv[2]) == "--restart";
#ifdef HN_L3_SIM_DRIVE
    if ((argc != 2 && !restart) || std::string(argv[1]) != "L3_SIM")
      throw std::invalid_argument("usage: loop_bridge_l3 L3_SIM [--restart HOST_BOOT MCU_BOOT GENERATION]");
    const auto board = HN_L3_SIM;
#else
    if ((argc != 2 && !restart) || (std::string(argv[1]) != "PCBA" && std::string(argv[1]) != "R7"))
      throw std::invalid_argument("usage: loop_bridge PCBA|R7 [--restart HOST_BOOT MCU_BOOT GENERATION]");
    const auto board = std::string(argv[1]) == "PCBA" ? HN_PCBA : HN_R7;
#endif
    uint32_t ids[] = {123, 456, 1};
    if (restart) {
      for (unsigned i = 0; i < 3; ++i) {
        std::istringstream input(argv[3+i]);
        ids[i] = number<uint32_t>(input);
        end_of_request(input);
        if (!ids[i]) throw std::invalid_argument("boot identity");
      }
    }
    Bridge bridge(board, restart, ids[0], ids[1], ids[2]);
    std::cout << std::boolalpha << std::setprecision(12);
    for (std::string line; std::getline(std::cin, line);) {
      std::istringstream request(line);
      bridge.run(request);
      if (!std::cout) return 1;
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
