cmake_minimum_required(VERSION 3.16)

add_library(auto_aim OBJECT
    armor.cpp
    classifier.cpp
    detector.cpp
    solver.cpp
    aimer.cpp
    target.cpp
    tracker.cpp
    voter.cpp
    shooter.cpp
    yolo.cpp
    yolos/rknn_yolo.cpp
    multithread/mt_detector.cpp
    pipeline.cpp
)

target_link_libraries(auto_aim PUBLIC io tools ${RKNN_RT_LIB} Threads::Threads)
