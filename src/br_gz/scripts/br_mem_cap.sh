#!/usr/bin/env bash
# Run a command with a memory limit, so a heavy sim (gz + cartographer) is killed alone
# when it uses too much RAM, not the desktop apps next to it.
# Usage: br_mem_cap.sh [MAX] command args...   (MAX like 2800M, default BR_MEM_MAX or 2800M)
set -u

MAX="${BR_MEM_MAX:-2800M}"
if [[ "${1:-}" =~ ^[0-9]+[KMG]$ ]]; then
	MAX="$1"
	shift
fi
[ $# -gt 0 ] || { echo "usage: br_mem_cap.sh [MAX] command args..." >&2; exit 2; }

# No user systemd (container, ssh without a session): run without the limit
if ! systemctl --user show-environment >/dev/null 2>&1; then
	echo "br_mem_cap: no user systemd, running without a memory limit" >&2
	exec "$@"
fi

# --scope keeps the same process, so the caller can still stop it by process group
exec systemd-run --user --scope -q -p MemoryMax="$MAX" -p MemorySwapMax=512M -- "$@"
