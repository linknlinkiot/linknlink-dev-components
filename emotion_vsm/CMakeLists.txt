idf_component_register(
    SRCS "emotion_vsm.cpp"
    INCLUDE_DIRS "."
    REQUIRES emotion_radar freertos log
)
