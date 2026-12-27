# Build the kernel test and benchmark against a prebuilt libTHEIA.a.
#   make [TREE=...] [PREBUILT=...] [OUT=...]
#   make run [CPU=2] [ROUNDS=200]
TREE     ?= $(abspath $(CURDIR)/../../..)
PREBUILT ?= $(TREE)/../release/build/inplace
EIGEN    ?= $(PREBUILT)/_deps/eigen-src
OUT      ?= $(CURDIR)/build
CXX      ?= g++
CPU      ?= 2
ROUNDS   ?= 200

# Flags of the wheel build: x86-64 baseline (SSE2), no -march.
CXXFLAGS ?= -O3 -DNDEBUG -std=c++17 -fPIC
DEFINES  = -DPYTHON_BUILD -DTHEIA_GFLAGS_NAMESPACE=google \
           -DTHEIA_HAS_THREAD_LOCAL_KEYWORD -DTHEIA_WITH_CUDA_SOLVERS=0
INCLUDES = $(addprefix -I$(TREE)/,libraries/miniglog . include src libraries \
             libraries/spectra libraries/Sophus libraries/cereal/include \
             libraries/stlplus3) -isystem $(EIGEN) -I$(CURDIR)
WARNINGS = -Wno-unknown-pragmas -Wno-sign-compare -Wno-subobject-linkage
LIBS     = $(PREBUILT)/lib/libTHEIA.a $(PREBUILT)/lib/libstlplus3.a -pthread

PROJ_OBJS = $(addprefix $(OUT)/,camera_projection_bench.o \
              projection_caller_fast.o projection_caller_rig.o \
              projection_caller_intrinsics.o)
BA_DIR = $(TREE)/src/theia/sfm/bundle_adjustment

all: $(OUT)/ba_kernels $(OUT)/camera_projection_bench

$(OUT)/ba_kernels.o: ba_kernels.cc $(wildcard *.h) \
    $(TREE)/src/theia/sfm/bundle_adjustment/fast_bundle_adjuster.cc
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) $(DEFINES) $(INCLUDES) $(WARNINGS) -c $< -o $@

$(OUT)/ba_kernels_asm.o: ba_kernels_asm.S
	@mkdir -p $(OUT)
	$(CXX) -c $< -o $@

$(OUT)/ba_kernels: $(OUT)/ba_kernels.o $(OUT)/ba_kernels_asm.o
	$(CXX) -Wl,--gc-sections $^ $(LIBS) -o $@

$(PROJ_OBJS): $(OUT)/%.o: %.cc projection_common.h $(wildcard $(BA_DIR)/*.h) \
    $(wildcard $(BA_DIR)/fast_*.cc)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) $(DEFINES) $(INCLUDES) $(WARNINGS) -c $< -o $@

$(OUT)/camera_projection_bench: $(PROJ_OBJS)
	$(CXX) -Wl,--gc-sections $^ $(LIBS) -o $@

run: all
	taskset -c $(CPU) $(OUT)/ba_kernels $(ROUNDS)
	taskset -c $(CPU) $(OUT)/camera_projection_bench $(ROUNDS)

clean:
	rm -rf $(OUT)

.PHONY: all run clean
