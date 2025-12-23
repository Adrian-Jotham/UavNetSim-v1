#!/bin/bash

# run_all_scenarios.sh
# This script runs 6 research scenarios for a given seed.

SEED=${1:-2025}
TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
BASE_RUN_ID="paper_study_${SEED}_${TIMESTAMP}"

echo "=========================================================="
echo "STARTING RESEARCH BATCH: SEED $SEED"
echo "=========================================================="

# Random Mission Generator (Generated once per batch)
# We pick a random edge for Start and a random opposite area for Goal
RAND_X1=$(( ( RANDOM % 480 ) + 10 ))
RAND_Y1=$(( ( RANDOM % 480 ) + 10 ))
RAND_Z1=100

RAND_X2=$(( ( RANDOM % 480 ) + 10 ))
RAND_Y2=$(( ( RANDOM % 480 ) + 10 ))
RAND_Z2=100

export MISSION_START="$RAND_X1,$RAND_Y1,$RAND_Z1"
export MISSION_GOAL="$RAND_X2,$RAND_Y2,$RAND_Z2"

echo "MISSION GEOMETRY FOR THIS BATCH:"
echo "  Start: $MISSION_START"
echo "  Goal:  $MISSION_GOAL"
echo "----------------------------------------------------------"

# Scenario Matrix: [Name] [STOCHASTIC_RELAYS] [W_FAST] [W_CONN]
SCENARIOS=(
    "Sto-Greedy True  1.0 0.0"
    "Sto-SIGMA  True  0.7 0.3"
)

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
