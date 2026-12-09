#!/usr/bin/env bash
# The robot station (pear/deploy/station) with one model, which a vLLM server on another machine serves: the page's
# service on the machine a robot is plugged into, in this terminal until it is stopped. The station's own file gives
# its robot; this recipe gives the model and the run directory.
#   export WORK_DIR=<work dir> STATION_CONFIG=<the station's file> SERVER=<host:port> NAME=<served name> RUN=<run dir>
#   bash examples/models/qwen3_8_27b_pear/deploy/run_station.sh
set -euo pipefail

# ---- user-adjustable ----
WORK_DIR=${WORK_DIR:?the directory scripts/install.sh built}
STATION_CONFIG=${STATION_CONFIG:?the configuration file of this station}
SERVER=${SERVER:?the model server, host:port}
NAME=${NAME:?the name the model is served under}
RUN=${RUN:?the run directory}
STATION_PYTHON=${STATION_PYTHON:-$WORK_DIR/envs/station/bin/python}
MODEL_LABEL=Qwen3.8-27B # what the page calls the model
CONTEXT_LIMIT=${CONTEXT_LIMIT:-260096} # the server's max_model_len: 65536 on two A100s (bf16), 260096 on four
MAX_IMAGES=${MAX_IMAGES:-180}         # the server's image cap: 60 at 65536, 120 at 131072, 180 at 260096
# ---- end user-adjustable ----

# the one model the page offers: the server's, through its OpenAI API
exec "$STATION_PYTHON" -m pear.deploy.station.cli gui --config "$STATION_CONFIG" \
  run_dir="$RUN" \
  default_model=served \
  models.served.label="$MODEL_LABEL" \
  models.served.client_class=pear.deploy.station.agent_loop.clients.vllm.VLLMClient \
  models.served.client.base_url="http://$SERVER/v1" \
  models.served.client.model="$NAME" \
  models.served.client.context_limit="$CONTEXT_LIMIT" \
  models.served.client.max_images="$MAX_IMAGES"
