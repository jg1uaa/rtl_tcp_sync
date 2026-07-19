TARGET = rtl_tcp_sync
CFLAGS = -pthread -Wall -g -O2 $(shell pkg-config --cflags --libs librtlsdr)

$(TARGET): $(TARGET).c
	$(CC) $< $(CFLAGS) -o $@

clean:
	rm -f $(TARGET)
