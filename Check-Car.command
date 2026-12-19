#!/bin/bash
cd "$(dirname "$0")" || exit 1
./car test
code=$?
echo
read -r -p "按回车关闭检查窗口。" _
exit "$code"
