# =============================================================================
# Makefile - Disaster Evacuation Simulator
#
# Windows : MSYS2 "MINGW64" shell, packages mingw-w64-x86_64-gcc,
#           mingw-w64-x86_64-freeglut, make   ->   run:  make
#           (mingw32-make from a plain cmd.exe prompt also works)
# Linux   : packages g++ make freeglut3-dev   ->   run:  make
# =============================================================================
CXX      ?= g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra

SRCS := main.cpp grid.cpp fire.cpp agents.cpp raster.cpp transform.cpp batch.cpp \
        render2d.cpp render3d.cpp minimap.cpp
OBJS := $(SRCS:.cpp=.o)

ifeq ($(OS),Windows_NT)
    TARGET := evac.exe
    LIBS   := -lfreeglut -lglu32 -lopengl32
    ifdef MSYSTEM
        RM := rm -f
    else
        RM := del /Q /F
    endif
else
    TARGET := evac
    LIBS   := -lglut -lGLU -lGL
    RM     := rm -f
endif

.PHONY: all clean run

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) -o $@ $(OBJS) $(LIBS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Header dependencies (rebuild when an included header changes)
main.o:      main.cpp config.h grid.h fire.h agents.h raster.h transform.h batch.h render2d.h render3d.h minimap.h
grid.o:      grid.cpp grid.h
fire.o:      fire.cpp fire.h grid.h config.h
agents.o:    agents.cpp agents.h grid.h config.h
raster.o:    raster.cpp raster.h
transform.o: transform.cpp transform.h grid.h raster.h
batch.o:     batch.cpp batch.h agents.h fire.h grid.h config.h
render2d.o:  render2d.cpp render2d.h raster.h grid.h agents.h transform.h batch.h
render3d.o:  render3d.cpp render3d.h render2d.h grid.h agents.h transform.h batch.h
minimap.o:   minimap.cpp minimap.h render2d.h raster.h grid.h agents.h transform.h batch.h

run: $(TARGET)
	./$(TARGET)

clean:
	$(RM) $(OBJS) $(TARGET)
