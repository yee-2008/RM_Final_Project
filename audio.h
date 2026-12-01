#ifndef AUDIO_H
#define AUDIO_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* ─── Includes ────────────────────────────────────────────────────────── */

#include <stdint.h>


/* ─── Constants / Macros ──────────────────────────────────────────────── */

#define AUDIO_BUFFER_SIZE 4096


/* ─── Function Prototypes ─────────────────────────────────────────────── */

void AudioInit(void);
void Audio_Service(void);
void StartPlay(void);
void EndPlay(void);


#ifdef __cplusplus
} /* extern "C" */
#endif /* __cplusplus */

#endif /* AUDIO_H */
