// Text output of the C core, callable from any task. It is delivered by src/main.cpp (BTP/TraceView),
// which registers the function at boot; before that (or without registration) the text is discarded.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*saida_fn)(int aviso, const char *texto);   // aviso = 2: error, 1: event (log panel), 0: terminal
void saida_registra(saida_fn fn);

// Text on the terminal (inside a command, it becomes its answer).
void saida_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Event (start/end of a run etc.): log panel and terminal.
void saida_aviso(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Failure of an operation (operacao.c): in the log as an error, and on the terminal.
void saida_erro(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#ifdef __cplusplus
}
#endif
