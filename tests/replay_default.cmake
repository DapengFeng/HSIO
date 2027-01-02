# Give each test a fresh output directory, as for real replay runs.
string(RANDOM LENGTH 12 instance)
set(base "${CMAKE_CURRENT_BINARY_DIR}/replay-test-${instance}")
set(imu "${base}/input/train/synthetic/imu")
file(MAKE_DIRECTORY "${imu}")
foreach(t RANGE 0 5)
    foreach(i RANGE 0 9)
        file(APPEND "${imu}/sample.txt" "${t}.${i} 0 0 0.04 0 0.1 9.81\n")
    endforeach()
endforeach()
foreach(name IN ITEMS implicit c3 invalid)
    set(args)
    if(NOT name STREQUAL "implicit")
        list(APPEND args --policy "${name}")
    endif()
    execute_process(
        COMMAND
            "${REPLAY}" --out "${base}/${name}" --root "${base}/input" ${args}
        RESULT_VARIABLE status
        ERROR_VARIABLE err
    )
    if(name STREQUAL "invalid")
        if(status EQUAL 0 OR NOT err MATCHES "unknown policy")
            message(
                FATAL_ERROR
                "Invalid policy accepted or unexpected error: ${err}"
            )
        endif()
    elseif(NOT status EQUAL 0)
        message(FATAL_ERROR "Replay failed: ${err}")
    endif()
endforeach()
file(READ "${base}/implicit/index.csv" index)
if(NOT index MATCHES "train,c3,synthetic,sample,")
    message(FATAL_ERROR "Unexpected default policy in replay index")
endif()
foreach(name IN ITEMS implicit c3)
    file(SHA256 "${base}/${name}/synthetic/sample.tum" ${name})
endforeach()
if(NOT implicit STREQUAL c3)
    message(FATAL_ERROR "Explicit and implicit replay disagree")
endif()
