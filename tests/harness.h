// 测试共用的开头：先包含标准库，再打开 main.cpp 的私有成员直接检查内部状态
#pragma once
#define _ALLOW_KEYWORD_MACROS
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>
#define private public
#define main blob_main
#include "main.cpp"
#undef main
#undef private
