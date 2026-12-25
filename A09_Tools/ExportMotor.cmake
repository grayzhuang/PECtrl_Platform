# SPDX-License-Identifier: Apache-2.0
# 相同工况由一个构建目标写入。不同检出或并行配置使用不同输出根。
foreach(id IN ITEMS DTPPMSM_01 DTPPMSM_02)
    set(dir "${DEST}/${id}")
    file(MAKE_DIRECTORY "${dir}")
    string(RANDOM LENGTH 12 nonce)
    set(tmp "${dir}/${nonce}.tmp")
    execute_process(COMMAND "${EXPORTER}" "${id}" OUTPUT_FILE "${tmp}"
                    COMMAND_ERROR_IS_FATAL ANY)
    file(READ "${tmp}" data)
    string(JSON actual GET "${data}" meta motorId)
    string(JSON version GET "${data}" meta schemaVersion)
    string(JSON source GET "${data}" meta sourceRevision)
    if(NOT actual STREQUAL id OR NOT version EQUAL 2 OR NOT source STREQUAL REVISION)
        message(FATAL_ERROR "电机快照身份或版本不匹配")
    endif()
    file(RENAME "${tmp}" "${dir}/MotorParam.json")
endforeach()
