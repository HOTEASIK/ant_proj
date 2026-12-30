#!/bin/bash
cd "$(dirname "$0")"; source ./env.sh; export PORT=8011 RECEIPT_S=12; ./run.sh >/dev/null & export RUN_PID=$!
for i in $(seq 40); do curl -s -o /dev/null http://127.0.0.1:$PORT/ && break; sleep .25; done; sleep 1
timeout 150 .venv/bin/python test_trial.py; R=$?; kill $RUN_PID; wait $RUN_PID 2>/dev/null; exit $R
