#!/usr/bin/env bash
echo "=========================================="
echo " Replay viewer ready at: http://localhost"
echo "=========================================="
docker compose -f docker-compose.replay.yaml up --abort-on-container-exit --exit-code-from krpc
docker compose -f docker-compose.replay.yaml down
