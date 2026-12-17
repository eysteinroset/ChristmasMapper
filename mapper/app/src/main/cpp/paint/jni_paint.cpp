// JNI for the "Living paint" renderer: the phone's preview runs the firmware's own paint.h.
#include <jni.h>

#include "paint.h"

extern "C" JNIEXPORT void JNICALL
Java_no_mappedchristmas_mapper_PaintNative_render(JNIEnv *env, jclass, jbyteArray cellsA, jbyteArray cellsB, jfloat mix,
                                                  jint n, jshortArray pos, jint ms, jbyteArray out) {
    if (!cellsA || !out || n <= 0) return;
    if (env->GetArrayLength(cellsA) < n * paint::CELL || env->GetArrayLength(out) < n * 3) return;
    if (cellsB && env->GetArrayLength(cellsB) < n * paint::CELL) cellsB = nullptr;
    jint posCount = pos ? env->GetArrayLength(pos) / 3 : 0;
    jbyte *a = env->GetByteArrayElements(cellsA, nullptr);
    jbyte *b = cellsB ? env->GetByteArrayElements(cellsB, nullptr) : nullptr;
    jshort *p = pos ? env->GetShortArrayElements(pos, nullptr) : nullptr;
    jbyte *o = env->GetByteArrayElements(out, nullptr);
    paint::render((const uint8_t *)a, (const uint8_t *)b, mix, n, (const int16_t *)p, posCount, (uint32_t)ms, (uint8_t *)o);
    env->ReleaseByteArrayElements(out, o, 0);
    if (p) env->ReleaseShortArrayElements(pos, p, JNI_ABORT);
    if (b) env->ReleaseByteArrayElements(cellsB, b, JNI_ABORT);
    env->ReleaseByteArrayElements(cellsA, a, JNI_ABORT);
}
