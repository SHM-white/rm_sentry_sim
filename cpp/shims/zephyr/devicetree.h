#pragma once
#define DT_ALIAS(name) name
#define DT_NODELABEL(name) name
#define DT_NODE_HAS_STATUS(node, status) 0
#define DT_HAS_ALIAS(name) 0
#define DEVICE_DT_GET(node) nullptr
#ifndef IS_ENABLED
#define IS_ENABLED(x) 0
#endif
