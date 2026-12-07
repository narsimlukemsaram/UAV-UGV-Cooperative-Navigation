# 查找 pwm_control_node 进程的 PID
PID=$(ps aux | grep '[p]wm_control' | awk '{print $2}')

# 检查是否找到了 PID
if [ -z "$PID" ]; then
    echo "pwm_control_node is not running."
else
    echo "Found pwm_control_node with PID: $PID. Killing it..."
    kill $PID
    # 如果普通 kill 不行，可以使用 -9 强制终止进程
    # kill -9 $PID
    echo "pwm_control_node process killed."
fi
