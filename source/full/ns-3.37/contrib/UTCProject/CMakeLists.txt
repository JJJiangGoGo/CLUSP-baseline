check_include_file_cxx(stdint.h HAVE_STDINT_H)
if(HAVE_STDINT_H)
    add_definitions(-DHAVE_STDINT_H)
endif()

find_package(OpenSSL REQUIRED COMPONENTS Crypto)


set(examples_as_tests_sources)
if(${ENABLE_EXAMPLES})
    set(examples_as_tests_sources
        #test/UTCProject-examples-test-suite.cc
        )
endif()

build_lib(
    LIBNAME UTCProject
    SOURCE_FILES
        model/uav-common.cpp
        model/uav-access.cpp
        model/uav-flow.cpp
        model/uav-execution.cpp
        model/uav-traffic.cpp
        model/uav-lifecycle.cpp
        model/uav-reliability.cpp
        model/reliable-business.cpp
        model/simulation-runtime.cpp
        model/resource-scheduler.cpp
        model/center-scheduling.cpp
        model/center-security.cpp
        model/center-traffic.cpp
        model/center-lifecycle.cpp
        model/buffer-config.cpp
        model/unified-frame.cc
        model/flow-key-crypto.cc
        model/repetition-coding.cc
        model/crc-check.cpp
        model/dynamic-power.cpp
        model/link-prediction.cpp
        model/dqn-scheduler.cpp
        model/ai-interference-detector.cpp
        model/simulation-metrics.cpp
        helper/UTCProject-helper.cc


    HEADER_FILES
        model/business-reliability.h
        model/reliable-business.h
        model/simulation-runtime.h
        model/resource-scheduler.h
        model/utc-thresholds.h
        model/link-budget-model.h
        model/uav-position-model.h
        model/utc-spectrum-radio.h
        model/interference-ber-model.h
        model/dsss-spreading.h
        model/anti-jam-resource-coordinator.h
        model/uav-common.h
        model/unified-frame.h
        model/repetition-coding.h
        model/center-controller.h
        model/dual-supercomputing-failover.h
        model/uav-node.h
        model/crc-check.h
        model/dynamic-power.h
        model/link-prediction.h
        model/dqn-scheduler.h
        model/buffer-config.h
        model/multi-channel.h
        model/navigation-correct.h
        model/massive-mimo.h
        model/multi-band.h
        model/noma.h
        model/crypto-manager.h
        model/security-crypto.h
        model/flow-key-security.h
        model/flow-key-crypto.h
        model/preloaded-profile.h
        model/ai-interference-detector.h
        model/simulation-metrics.h
        model/downlink-deadline-scheduler.h
        model/latency-guard.h
        helper/UTCProject-helper.h


    LIBRARIES_TO_LINK
        ${libcore}
        ${libnetwork}
        ${libinternet}
        ${libpoint-to-point}
        ${libapplications}
        ${libflow-monitor}
        ${libspectrum}
        ${libmobility}
        ${libpropagation}
        ${libantenna}
        OpenSSL::Crypto

    TEST_SOURCES
        ${examples_as_tests_sources}
)
