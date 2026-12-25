#pragma once
// system(cmd), but the shell gets none of kestrel's descriptors. system()
// handed it every one not marked CLOEXEC, and what the command leaves running
// (hostapd and udhcpd, the radio daemon, a restart's background shell) kept
// them: the decoder's buffers, the screen's DRM file. Same return value as
// system(); the shell starts with no signal blocked, at the normal scheduling
// policy and on every core, whatever thread asks (a real-time one's child
// would be real-time, and so would all it starts).
int run_shell(const char* cmd);

#include <spawn.h>
// Close inherited nonstandard descriptors; nonzero is a spawn action error.
int spawn_close_descriptors(posix_spawn_file_actions_t* fa);
