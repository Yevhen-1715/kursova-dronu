#!/bin/bash
repeats="${1:-3}"
fly="$(dirname "$0")/fly.sh"

run() {
    local name="$1"
    shift
    if "$fly" "$name" "$@" > /dev/null 2>&1; then
        echo "$name: успішно"
    else
        echo "$name: НЕ завершено"
    fi
}

for i in $(seq "$repeats"); do
    run "t2_base_$i" scenario:=none tolerance:=0.2
    run "t3_static_$i" scenario:=static
    run "t4_dynamic_$i" scenario:=dynamic
    run "t5_tolerance_010_$i" scenario:=none tolerance:=0.1
    run "t5_tolerance_040_$i" scenario:=none tolerance:=0.4
done
