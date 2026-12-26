/* Test-harness replacement for libk4a's k4ainternal/logging.h, whose real version
 * needs the SDK's C++ logger. Same macro names; logging compiled out, TRACE_* pass
 * the result through unchanged. */
#ifndef K4A_REF_STUB_LOGGING_H
#define K4A_REF_STUB_LOGGING_H

#include <k4a/k4atypes.h>
#include <string.h>
#include <stdbool.h>

#define LOG_TRACE(...) ((void)0)
#define LOG_INFO(...) ((void)0)
#define LOG_WARNING(...) ((void)0)
#define LOG_ERROR(...) ((void)0)
#define LOG_CRITICAL(...) ((void)0)

#define TRACE_CALL(_call_) (_call_)
#define TRACE_BUFFER_CALL(_call_) (_call_)
#define K4A_RESULT_FROM_BOOL(_call_) ((_call_) ? K4A_RESULT_SUCCEEDED : K4A_RESULT_FAILED)

#define RETURN_VALUE_IF_ARG(_fail_value_, _expression_)                                                                \
    if ((_expression_))                                                                                                \
    {                                                                                                                  \
        return _fail_value_;                                                                                           \
    }
#define RETURN_VALUE_IF_HANDLE_INVALID(_fail_value_, _type_, _handle_)                                                 \
    if ((NULL == _type_##_get_context(_handle_)))                                                                      \
    {                                                                                                                  \
        return _fail_value_;                                                                                           \
    }
#define VOID_VALUE

#include <k4ainternal/handle.h>

#endif
