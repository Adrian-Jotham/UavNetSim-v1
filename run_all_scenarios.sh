#!/bin/bash

# run_all_scenarios.sh
# This script runs 6 research scenarios for a given seed.

SEED=${1:-2025}
TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
BASE_RUN_ID="paper_study_${SEED}_${TIMESTAMP}"

echo "=========================================================="
echo "STARTING RESEARCH BATCH: SEED $SEED"
echo "=========================================================="

# Scenario Matrix: [Name] [STOCHASTIC_RELAYS] [W_FAST] [W_CONN]
SCENARIOS=(
    "Sto-Greedy True  0.9 0.1"
    "Sto-Ideal  True  0.4 0.6"
    "Sto-Conn   True  0.1 0.9"
)

# SCENARIOS=(
#     "Det-Greedy False 0.9 0.1"
#     "Det-Ideal  False 0.4 0.6"
#     "Det-Conn   False 0.1 0.9"
#     "Sto-Greedy True  0.9 0.1"
#     "Sto-Ideal  True  0.4 0.6"
#     "Sto-Conn   True  0.1 0.9"
# )


for scenario in "${SCENARIOS[@]}"; do
    read -r NAME STO FAST CONN <<< "$scenario"
    
    RUN_ID="${BASE_RUN_ID}_${NAME}"
    echo "----------------------------------------------------------"
    echo "RUNNING SCENARIO: $NAME"
    echo "  Stochastic: $STO"
    echo "  W_Fast: $FAST, W_Conn: $CONN"
    echo "----------------------------------------------------------"

    # Export variables for the Python script
    export RUN_ID=$RUN_ID
    export STOCHASTIC_RELAYS=$STO
    export PLANNER_W_FAST=$FAST
    export PLANNER_W_CONN=$CONN

    /home/zenith/Documents/UavNetSim-v1/.venv/bin/python main.py
done

echo "=========================================================="
echo "BATCH COMPLETE. All logs and summaries are in logs/${BASE_RUN_ID}_*"
echo "=========================================================="
