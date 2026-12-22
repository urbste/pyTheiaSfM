if (${BUILD_TESTING})
  add_subdirectory(gtest)
endif (${BUILD_TESTING})

# Cereal for portable IO.
add_subdirectory(cereal)

# STLPlus for filepath tools.
add_subdirectory(stlplus3)
