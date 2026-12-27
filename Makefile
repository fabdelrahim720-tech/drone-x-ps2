EE_BIN = DRONEX.ELF
EE_OBJS = src/main.o src/physics.o src/render_gs.o src/pad_input.o
EE_LIBS = -lpad -ldma -lgraph -ldraw -ldebug -lm

all: $(EE_BIN)

clean:
	rm -f $(EE_BIN) $(EE_OBJS)

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
