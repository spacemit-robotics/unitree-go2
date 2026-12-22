# SPDX-License-Identifier: Apache-2.0
# Short lease from the body runtime. The controller rotates the ticket on
# cancellation, handover and expiry. A zero command.start_ns is a heartbeat.
int64 ticket
int64 stamp_ns
bool enable
FollowVelocity command
