#pragma once

namespace rvd {
// The furthest transport boundary observed locally. A complete write does not imply peer delivery.
enum class ExchangeProgress { NotAttempted, WriteAttempted, RequestWritten, ReplyReceived };
}  // namespace rvd
