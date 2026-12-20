PHY := ../components/dect_phy
CFLAGS ?= -O2 -g -Wall -Wextra -std=gnu11
SRCS := test_phy.c $(PHY)/dect_mac.c $(PHY)/dect_gfsk.c $(PHY)/dect_rx.c $(PHY)/dect_dlc.c $(PHY)/dect_nwk.c $(PHY)/dect_auth.c $(PHY)/g726.c

test_phy: $(SRCS) $(PHY)/include/dect_phy.h $(PHY)/include/dect_dlc.h $(PHY)/include/dect_nwk.h $(PHY)/include/dect_auth.h $(PHY)/include/g726.h
	$(CC) $(CFLAGS) -I$(PHY)/include -I. -o $@ $(SRCS) -lm

test: test_phy libg726.so
	./test_phy
	python3 -W ignore test_bridge.py

clean:
	rm -f test_phy libg726.so

.PHONY: test clean

dect_file: dect_file.c $(PHY)/dect_mac.c $(PHY)/dect_gfsk.c $(PHY)/dect_rx.c $(PHY)/include/dect_phy.h
	$(CC) $(CFLAGS) -I$(PHY)/include -o $@ dect_file.c $(PHY)/dect_mac.c $(PHY)/dect_gfsk.c $(PHY)/dect_rx.c -lm

libg726.so: $(PHY)/g726.c $(PHY)/include/g726.h
	$(CC) -O2 -Wall -shared -fPIC -I$(PHY)/include -o $@ $(PHY)/g726.c
