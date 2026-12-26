#!/bin/sh
# usage: count50.sh file : failures per airframe and lost "holds" flights
awk '/^50 cm glider/{a="50cm"} /^EasyStar 3$/{a="EasyStar"} /^eleven/{a="long"} /FAIL/{n[a]++} /FAIL (still flying|circles)/{lost[a]++} END{printf "50cm %d fails (%d lost-flight checks), EasyStar %d fails, total line: ", n["50cm"], lost["50cm"], n["EasyStar"]}' "$1"; tail -1 "$1"
