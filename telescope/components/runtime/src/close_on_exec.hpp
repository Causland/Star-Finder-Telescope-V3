/// @file
/// Socket type flag that makes a new socket close-on-exec, on platforms that have `exec`.

#pragma once

#include <sys/socket.h>

namespace runtime
{

#ifdef __linux__
/// Added to the socket type, so a re-exec'd simulator does not inherit the socket and can bind
/// the same port again. lwIP has no `exec`, so it needs none.
inline constexpr int CLOSE_ON_EXEC{SOCK_CLOEXEC};
#else
inline constexpr int CLOSE_ON_EXEC{0};
#endif

} // namespace runtime
