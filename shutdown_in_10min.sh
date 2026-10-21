#!/bin/bash
# Schedule a system shutdown in 10 minutes.
# Cancel anytime before it fires with: sudo shutdown -c

MINUTES=10

sudo shutdown -h "+${MINUTES}" "System will shut down in ${MINUTES} minutes (scheduled by shutdown_in_10min.sh). Cancel: sudo shutdown -c"

echo "Shutdown scheduled in ${MINUTES} minutes."
echo "To cancel: sudo shutdown -c"
