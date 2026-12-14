ifeq ($(strip $(DEVKITARM)),)
$(error DEVKITARM is not set. Install devkitPro with the 3ds-dev package)
endif

include $(DEVKITARM)/3ds_rules

ARCH    := -march=armv6k -mtune=mpcore -mfloat-abi=hard -mtp=soft
CFLAGS  := -O2 -ffast-math -Wall $(ARCH) -D__3DS__ -I$(CTRULIB)/include
LDFLAGS := -specs=3dsx.specs $(ARCH)
ASFLAGS := -march=armv6k -mfpu=vfp -mfloat-abi=hard

all: kart3d.3dsx

vshader.shbin: vshader.v.pica
	picasso -o $@ $<

vshader.shbin.o: vshader.shbin
	bin2s $< | $(AS) $(ASFLAGS) -o $@

kart3d.elf: main_3d.c kartmodel.h tracks.h drain.h vshader.shbin.o
	$(CC) $(CFLAGS) $(LDFLAGS) main_3d.c vshader.shbin.o -L$(CTRULIB)/lib -lcitro3d -lctru -lm -o $@

kart3d.3dsx: kart3d.elf
	3dsxtool $< $@

clean:
	rm -f *.elf *.3dsx *.shbin *.shbin.o
