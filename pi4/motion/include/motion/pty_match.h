#pragma once

namespace motion {
// 只接受继承的 PTY master，不能指定 USB 设备路径。
int runPtyMatch(int argc, char** argv);
}
