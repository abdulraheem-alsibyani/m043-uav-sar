#!/bin/bash
# Usage: ./start_streams.sh MAC_IP [aes]
MAC_IP=${1:?usage: ./start_streams.sh MAC_IP [aes]}
export LIBCAMERA_PIPELINES_MATCH_LIST=rpi/vc4
export LIBCAMERA_LOG_LEVELS='*:ERROR'
if [ "$2" = "aes" ]; then
  python3 ~/aes_link.py tx "$MAC_IP" &
  AES_PID=$!
  DEST=127.0.0.1; P_RGB=7000; P_THM=7001
else
  DEST=$MAC_IP; P_RGB=5000; P_THM=5001
fi
trap 'echo "$(date +%T) stopping"; [ -n "$AES_PID" ] && kill $AES_PID; exit 0' INT TERM
rpicam-vid -n -t 0 --mode 2304:1296 --width 1600 --height 900 --framerate 30 \
  --codec h264 --inline --intra 30 --bitrate 4000000 -o - \
  | ffmpeg -loglevel error -fflags +genpts -f h264 -framerate 30 -i - -c copy -f mpegts "udp://$DEST:$P_RGB?pkt_size=1316" &
sleep 3
while true; do
  THERM=$(ls /dev/v4l/by-id/*tdk*index0 2>/dev/null)
  if [ -n "$THERM" ]; then
    echo "$(date +%T) thermal stream starting"
    ffmpeg -loglevel error -f v4l2 -input_format yuyv422 -video_size 640x512 -i "$THERM" \
      -vf fps=30,format=yuv420p -c:v libx264 -preset ultrafast -tune zerolatency -b:v 1M -g 30 \
      -f mpegts "udp://$DEST:$P_THM?pkt_size=1316"
    echo "$(date +%T) thermal stream stopped"
  fi
  sleep 1
done
