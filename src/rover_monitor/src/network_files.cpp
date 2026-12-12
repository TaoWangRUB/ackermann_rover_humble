#include "rover_monitor/network_files.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <string_view>
#include <system_error>

namespace rover_monitor
{
namespace network
{

namespace
{

// Longest texts taken from the state file or a command. An SSID is at most
// 32 bytes; the limits leave room for escaped characters and plain words.
constexpr std::size_t kMaxSsidBytes = 64;
constexpr std::size_t kMaxDetailBytes = 200;
constexpr std::size_t kMaxIdBytes = 128;
constexpr std::size_t kMaxQuotedModeBytes = 32;
constexpr std::size_t kMaxAddressChars = 45;  // the longest IPv6 address text
// The rover's own network is a /24: room for 253 devices besides the rover.
constexpr int32_t kMaxClients = 255;

// --- Text helpers: the same approach as the supervisor file (readiness.cpp) ---

std::string_view trim(std::string_view text)
{
  const char * const kSpace = " \t\r\n";
  const auto first = text.find_first_not_of(kSpace);
  if (first == std::string_view::npos) {
    return {};
  }
  const auto last = text.find_last_not_of(kSpace);
  return text.substr(first, last - first + 1);
}

// Split "key=value" at the first '='. False when there is no '='.
bool split_key_value(std::string_view line, std::string_view & key, std::string_view & value)
{
  const auto eq = line.find('=');
  if (eq == std::string_view::npos) {
    return false;
  }
  key = trim(line.substr(0, eq));
  value = trim(line.substr(eq + 1));
  return true;
}

// The whole text must be one decimal number that fits IntT.
template<typename IntT>
bool parse_int(std::string_view text, IntT & value)
{
  if (text.empty()) {
    return false;
  }
  const char * const end = text.data() + text.size();
  IntT parsed{};
  const auto result = std::from_chars(text.data(), end, parsed);
  if (result.ec != std::errc() || result.ptr != end) {
    return false;
  }
  value = parsed;
  return true;
}

bool is_one_of(std::string_view value, std::initializer_list<std::string_view> allowed)
{
  for (const std::string_view candidate : allowed) {
    if (value == candidate) {
      return true;
    }
  }
  return false;
}

// Length of the valid UTF-8 sequence that starts `text` (not empty), 0 when
// the bytes there are not UTF-8.
std::size_t utf8_sequence_length(std::string_view text)
{
  const auto lead = static_cast<unsigned char>(text[0]);
  std::size_t length = 0;
  if (lead < 0x80) {
    return 1;
  } else if (lead >= 0xC2 && lead <= 0xDF) {
    length = 2;
  } else if (lead >= 0xE0 && lead <= 0xEF) {
    length = 3;
  } else if (lead >= 0xF0 && lead <= 0xF4) {
    length = 4;
  } else {
    return 0;  // a continuation byte, an overlong lead (C0, C1) or beyond U+10FFFF
  }
  if (text.size() < length) {
    return 0;
  }
  for (std::size_t i = 1; i < length; ++i) {
    if ((static_cast<unsigned char>(text[i]) & 0xC0) != 0x80) {
      return 0;
    }
  }
  // Overlong forms, UTF-16 surrogates and code points beyond U+10FFFF.
  const auto second = static_cast<unsigned char>(text[1]);
  if ((lead == 0xE0 && second < 0xA0) || (lead == 0xED && second > 0x9F) ||
    (lead == 0xF0 && second < 0x90) || (lead == 0xF4 && second > 0x8F))
  {
    return 0;
  }
  return length;
}

// Free text from another program, for the operator's page: one line of valid
// UTF-8, at most max_bytes long and never cut inside a character. Control
// characters become spaces, bytes that are not UTF-8 become '?'.
std::string clean_text(std::string_view text, std::size_t max_bytes)
{
  text = trim(text);
  std::string out;
  while (!text.empty()) {
    std::size_t length = utf8_sequence_length(text);
    std::string_view piece;
    if (length == 0) {
      piece = "?";
      length = 1;
    } else if (length == 1 && (static_cast<unsigned char>(text[0]) < 0x20 || text[0] == 0x7f)) {
      piece = " ";
    } else {
      piece = text.substr(0, length);
    }
    if (out.size() + piece.size() > max_bytes) {
      break;
    }
    out.append(piece);
    text.remove_prefix(length);
  }
  return out;
}

// The rover's address ends up in a link on the page, so only the characters
// of an IP address pass; anything else leaves the address empty.
std::string clean_address(std::string_view text)
{
  text = trim(text);
  if (text.empty() || text.size() > kMaxAddressChars) {
    return {};
  }
  for (const char c : text) {
    const bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
      (c >= 'A' && c <= 'F') || c == '.' || c == ':';
    if (!ok) {
      return {};
    }
  }
  return std::string(text);
}

std::string errno_text(int error)
{
  return std::error_code(error, std::generic_category()).message();
}

// At most max_bytes of a regular file; nothing for anything else.
std::optional<std::string> read_regular_file(const std::string & path, std::size_t max_bytes)
{
  if (path.empty()) {
    return std::nullopt;
  }
  // O_NONBLOCK: opening a FIFO for reading would otherwise wait for a writer,
  // and the heartbeat (with every command) would wait with it.
  const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
  if (fd < 0) {
    return std::nullopt;
  }
  struct stat info {};
  if (::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode)) {
    ::close(fd);
    return std::nullopt;
  }
  // One byte more than allowed tells a file that is too large from one that fits.
  std::string text(max_bytes + 1, '\0');
  std::size_t size = 0;
  while (size < text.size()) {
    const ssize_t got = ::read(fd, &text[size], text.size() - size);
    if (got < 0 && errno == EINTR) {
      continue;
    }
    if (got < 0) {
      ::close(fd);
      return std::nullopt;
    }
    if (got == 0) {
      break;
    }
    size += static_cast<std::size_t>(got);
  }
  ::close(fd);
  text.resize(size);
  if (size > max_bytes) {
    // Only complete lines within the limit: a line cut in the middle could
    // turn "clients=12" into "clients=1".
    text.resize(max_bytes);
    const auto last_newline = text.rfind('\n');
    text.resize(last_newline == std::string::npos ? 0 : last_newline + 1);
  }
  return text;
}

}  // namespace

// --- Wire values --------------------------------------------------------------

bool is_valid_mode(const std::string & mode)
{
  return is_one_of(mode, {"auto", "rover", "home"});
}

std::string unknown_mode_message(const std::string & mode)
{
  return "Unknown Wi-Fi mode \"" + clean_text(mode, kMaxQuotedModeBytes) +
         "\": use auto, rover or home.";
}

std::string accepted_message(const std::string & mode, const std::optional<NetworkState> & state)
{
  if (mode == "rover") {
    std::string ssid = kDefaultRoverSsid;
    std::string address = kDefaultRoverAddress;
    // While the rover is on home Wi-Fi, the state names the home network.
    if (state && state->active == "rover") {
      if (!state->ssid.empty()) {
        ssid = state->ssid;
      }
      if (!state->address.empty()) {
        address = state->address;
      }
    }
    // Port 8080: the Control Center that runs on the rover (design D5).
    return "The rover switches to its own Wi-Fi \"" + ssid + "\": join it and open http://" +
           address + ":8080.";
  }
  if (mode == "home") {
    return kAcceptedHome;
  }
  if (mode == "auto") {
    return kAcceptedAuto;
  }
  return {};
}

// --- Files written here ------------------------------------------------------

std::string format_request(
  const std::string & cmd_id, const std::string & mode, int64_t requested_epoch_s)
{
  return "id=" + clean_text(cmd_id, kMaxIdBytes) +
         "\nmode=" + clean_text(mode, kMaxQuotedModeBytes) +
         "\nrequested=" + std::to_string(requested_epoch_s) + "\n";
}

std::string format_vehicle_state(int64_t updated_epoch_s, bool armed, bool px4_connected)
{
  return "updated=" + std::to_string(updated_epoch_s) +
         "\narmed=" + (armed ? "1" : "0") +
         "\npx4_connected=" + (px4_connected ? "1" : "0") + "\n";
}

// --- The service's state file -------------------------------------------------

std::optional<NetworkState> parse_network_state(const std::string & text)
{
  NetworkState state;
  bool have_updated = false;
  std::string_view rest(text);
  while (!rest.empty()) {
    const auto end = rest.find('\n');
    const std::string_view line = trim(rest.substr(0, end));
    rest = end == std::string_view::npos ? std::string_view() : rest.substr(end + 1);
    std::string_view key;
    std::string_view value;
    if (line.empty() || line.front() == '#' || !split_key_value(line, key, value)) {
      continue;
    }
    if (key == "updated") {
      have_updated = parse_int(value, state.updated) && state.updated > 0;
    } else if (key == "mode") {
      state.mode = is_one_of(value, {"auto", "rover", "home"}) ? std::string(value) : "";
    } else if (key == "active") {
      state.active =
        is_one_of(value, {"home", "rover", "switching", "none"}) ? std::string(value) : "";
    } else if (key == "ssid") {
      state.ssid = clean_text(value, kMaxSsidBytes);
    } else if (key == "address") {
      state.address = clean_address(value);
    } else if (key == "clients") {
      int32_t clients = 0;
      state.clients =
        parse_int(value, clients) && clients >= 0 && clients <= kMaxClients ? clients : 0;
    } else if (key == "detail") {
      state.detail = clean_text(value, kMaxDetailBytes);
    } else if (key == "revert_at") {
      int64_t revert_at = 0;
      state.revert_at = parse_int(value, revert_at) && revert_at > 0 ? revert_at : 0;
    } else if (key == "last_id") {
      state.last_id = clean_text(value, kMaxIdBytes);
    } else if (key == "last_result") {
      state.last_result =
        is_one_of(value, {"", "ok", "reverted", "failed", "refused"}) ? std::string(value) : "";
    }
  }
  if (!have_updated || state.mode.empty() || state.active.empty()) {
    return std::nullopt;
  }
  return state;
}

bool is_fresh(int64_t updated_epoch_s, int64_t now_epoch_s, double stale_s)
{
  // In double: the difference of two arbitrary int64 values may not fit one.
  const double age_s = static_cast<double>(now_epoch_s) - static_cast<double>(updated_epoch_s);
  return std::fabs(age_s) <= stale_s;
}

int32_t revert_in_s(int64_t revert_at_epoch_s, int64_t now_epoch_s)
{
  if (revert_at_epoch_s <= 0 || revert_at_epoch_s <= now_epoch_s) {
    return 0;
  }
  // revert_at > now, so the difference is positive and exact in uint64.
  const uint64_t left = static_cast<uint64_t>(revert_at_epoch_s) -
    static_cast<uint64_t>(now_epoch_s);
  constexpr auto kMax = static_cast<uint64_t>(std::numeric_limits<int32_t>::max());
  return left > kMax ? std::numeric_limits<int32_t>::max() : static_cast<int32_t>(left);
}

// --- File access ---------------------------------------------------------------

std::optional<NetworkState> load_network_state(
  const std::string & path, int64_t now_epoch_s, double stale_s)
{
  const std::optional<std::string> text = read_regular_file(path, kMaxStateFileBytes);
  if (!text) {
    return std::nullopt;
  }
  std::optional<NetworkState> state = parse_network_state(*text);
  if (!state || !is_fresh(state->updated, now_epoch_s, stale_s)) {
    return std::nullopt;
  }
  return state;
}

std::string write_file_atomically(const std::string & path, const std::string & text)
{
  if (path.empty()) {
    return "no file is configured";
  }
  const std::filesystem::path target(path);
  const std::filesystem::path name = target.filename();
  if (name.empty() || name == "." || name == "..") {
    return "'" + path + "' is not a file name";
  }
  std::filesystem::path directory = target.parent_path();
  if (directory.empty()) {
    directory = ".";
  }
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  if (error) {
    return "cannot create " + directory.string() + ": " + error.message();
  }

  // A unique temporary name: two writers never mix their files, and a link
  // planted at the name is not followed (mkostemp creates it exclusively).
  std::string temporary = (directory / ("." + name.string() + ".XXXXXX")).string();
  const int fd = ::mkostemp(temporary.data(), O_CLOEXEC);
  if (fd < 0) {
    return "cannot create a file in " + directory.string() + ": " + errno_text(errno);
  }
  int failure = 0;
  // mkostemp makes the file readable by its owner only.
  if (::fchmod(fd, 0644) != 0) {
    failure = errno;
  }
  std::size_t written = 0;
  while (failure == 0 && written < text.size()) {
    const ssize_t done = ::write(fd, text.data() + written, text.size() - written);
    if (done < 0 && errno == EINTR) {
      continue;
    }
    if (done <= 0) {
      failure = done < 0 ? errno : EIO;
      break;
    }
    written += static_cast<std::size_t>(done);
  }
  if (::close(fd) != 0 && failure == 0) {
    failure = errno;
  }
  // No fsync: the files live in /dev/shm and only have to last until the next
  // write, not a power cut; on a disk it would hold up the heartbeat.
  if (failure == 0 && ::rename(temporary.c_str(), path.c_str()) != 0) {
    failure = errno;
  }
  if (failure != 0) {
    ::unlink(temporary.c_str());
    return "cannot write " + path + ": " + errno_text(failure);
  }
  return {};
}

}  // namespace network
}  // namespace rover_monitor
