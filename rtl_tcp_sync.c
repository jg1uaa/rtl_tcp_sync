// SPDX-License-Identifier: GPL-2.0
// SPDX-FileCopyrightText: 2026 SASANO Takayoshi <uaa@uaa.org.uk>

/*
 * rtl_tcp_sync - rtl-tcp with rtlsdr_read_sync()
 *
 * based on original rtl-tcp (with rtlsdr_read_async),
 * by Steve Markgraf <steve@steve-m.de> and Hoernchen <la@tfc-server.de>
 */

#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <poll.h>
#include <errno.h>
#include <rtl-sdr.h>

#define DEFAULT_SAMPLE_RATE 2048000
#define DEFAULT_FREQ 100000000
#define DEFAULT_PORT 1234
#define DEFAULT_ADDR "127.0.0.1"
#define DEFAULT_BUFFER_SIZE (128 * 1024)

#define TCP_MAX_SOCKET 2

struct rtltcp_command {
	uint8_t cmd;
	uint32_t par;
} __attribute__((packed));

struct dongle_info_t {
	char magic[4];
	uint32_t type;
	uint32_t gain_count;
};

enum cmd_num {
	CMD_NONE,			/* 0x00 */
	CMD_SET_CENTER_FREQ,		/* 0x01 */
	CMD_SET_SAMPLE_RATE,		/* 0x02 */
	CMD_SET_TUNER_GAIN_MODE,	/* 0x03 */
	CMD_SET_TUNER_GAIN,		/* 0x04 */
	CMD_SET_FREQ_CORRECTION,	/* 0x05 */
	CMD_SET_TUNER_IF_GAIN,		/* 0x06 */
	CMD_SET_TESTMODE,		/* 0x07 */
	CMD_SET_AGC_MODE,		/* 0x08 */
	CMD_SET_DIRECT_SAMPLING,	/* 0x09 */
	CMD_SET_OFFSET_TUNING,		/* 0x0a */
	CMD_SET_RTL_XTAL_FREQ,		/* 0x0b */
	CMD_SET_TUNER_XTAL_FREQ,	/* 0x0c */
	CMD_SET_GAIN_BY_INDEX,		/* 0x0d */
	CMD_SET_BIAS_TEE,		/* 0x0e */
	CMD_END,			/* 0x0f */
};

struct rtltcp_def {
	char *msg;
	int (*func)(uint32_t);
};

static int do_set_center_freq(uint32_t);
static int do_set_sample_rate(uint32_t);
static int do_set_gain_mode(uint32_t);
static int do_set_tuner_gain(uint32_t);
static int do_freq_correction(uint32_t);
static int do_if_gain(uint32_t);
static int do_testmode(uint32_t);
static int do_agc_mode(uint32_t);
static int do_set_direct_sampling(uint32_t);
static int do_offset_tuning(uint32_t);
static int do_rtl_xtal_freq(uint32_t);
static int do_tuner_xtal_freq(uint32_t);
static int do_set_gain_by_index(uint32_t);
static int do_set_bias_tee(uint32_t);

struct rtltcp_def cmd_def[] = {
	[CMD_NONE] = {"none", NULL},
	[CMD_SET_CENTER_FREQ] = {"set freq", do_set_center_freq},
	[CMD_SET_SAMPLE_RATE] = {"set sample rate", do_set_sample_rate},
	[CMD_SET_TUNER_GAIN_MODE] = {"set gain mode", do_set_gain_mode},
	[CMD_SET_TUNER_GAIN] = {"set gain", do_set_tuner_gain},
	[CMD_SET_FREQ_CORRECTION] = {"set freq correction", do_freq_correction},
	[CMD_SET_TUNER_IF_GAIN] = {"set if gain", do_if_gain},
	[CMD_SET_TESTMODE] = {"set test mode", do_testmode},
	[CMD_SET_AGC_MODE] = {"set agc mode", do_agc_mode},
	[CMD_SET_DIRECT_SAMPLING] = {"set direct sampling", do_set_direct_sampling},
	[CMD_SET_OFFSET_TUNING] = {"set offset tuning", do_offset_tuning},
	[CMD_SET_RTL_XTAL_FREQ] = {"set rtl xtal", do_rtl_xtal_freq},
	[CMD_SET_TUNER_XTAL_FREQ] = {"set tuner xtal", do_tuner_xtal_freq},
	[CMD_SET_GAIN_BY_INDEX] = {"set tuner gain by index", do_set_gain_by_index},
	[CMD_SET_BIAS_TEE] = {"set bias tee", do_set_bias_tee},
};

static rtlsdr_dev_t *rtl_dev = NULL;
static int device_index = -1;
static char *addr = DEFAULT_ADDR;
static int port = DEFAULT_PORT;
static int rxbuffer_size = DEFAULT_BUFFER_SIZE;
static char *rxbuffer = NULL;
static int sockfd;
static struct dongle_info_t dongle_info;

/* variables for thread communication */
static pthread_mutex_t mutex;
static pthread_cond_t cond;
struct rtltcp_command cmd_buffer = {CMD_NONE, 0};
static bool receiver_is_running = false;
static int32_t direct_sampling = 0;
static int32_t ppm_error = 0;
static uint32_t sample_rate = DEFAULT_SAMPLE_RATE;
static uint32_t frequency = DEFAULT_FREQ;
static int32_t gain = 0;
static int32_t enable_biastee = 0;

static int do_set_center_freq(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_center_freq(rtl_dev, frequency = par)) < 0)
		fprintf(stderr, "rtlsdr_set_center_freq %d\n", r);
	return r;
}

static int do_set_sample_rate(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_sample_rate(rtl_dev, sample_rate = par)) < 0)
		fprintf(stderr, "rtlsdr_set_sample_rate %d\n", r);
	return r;
}

static int do_set_gain_mode(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_tuner_gain_mode(rtl_dev, par)) < 0)
		fprintf(stderr, "rtlsdr_set_tuner_gain_mode %d\n", r);
	return r;
}

static int do_set_tuner_gain(uint32_t par)
{
	int r;

	if ((r  = rtlsdr_set_tuner_gain(rtl_dev, gain = par)) < 0)
		fprintf(stderr, "rtlsdr_set_tuner_gain %d\n", r);
	return r;
}

static int do_freq_correction(uint32_t par)
{
	int r, n = (int)par;
	bool ignore;

	/* get current setting */
	r = rtlsdr_get_freq_correction(rtl_dev);

	/* if same value, error -2 will occur -> ignore it */
	ignore = (r == n);

	/* set new value */
	if ((r = rtlsdr_set_freq_correction(rtl_dev, ppm_error = n)) < 0) {
		fprintf(stderr, "rtlsdr_set_freq_correction %d %s\n",
			r, ignore ? "(ignored)" : "");
	}
	return ignore ? 0 : r;
}

static int do_if_gain(uint32_t par)
{
	int r;
	uint16_t if_stage = par >> 16;
	uint16_t if_gain = par & 0xffff;

	if ((r= rtlsdr_set_tuner_if_gain(rtl_dev, if_stage, if_gain)) < 0)
		fprintf(stderr, "rtlsdr_set_tuner_if_gain %d\n", r);
	return r;
}

static int do_testmode(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_testmode(rtl_dev, par)) < 0)
		fprintf(stderr, "rtlsdr_set_testmode %d\n", r);
	return r;
}

static int do_agc_mode(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_agc_mode(rtl_dev, par)) < 0)
		fprintf(stderr, "rtlsdr_set_agc_mode %d\n", r);
	return r;
}

static int do_set_direct_sampling(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_direct_sampling(rtl_dev,
					    direct_sampling = par)) < 0)
		fprintf(stderr, "rtlsdr_set_direct_sampling %d\n", r);
	return r;
}

static int do_offset_tuning(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_offset_tuning(rtl_dev, par)) < 0)
		fprintf(stderr, "rtlsdr_set_offset_tuning %d\n", r);
	return r;
}

static int do_rtl_xtal_freq(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_xtal_freq(rtl_dev, par, 0)) < 0)
		fprintf(stderr, "rtlsdr_set_xtal_freq (rtl) %d\n", r);
	return r;
}

static int do_tuner_xtal_freq(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_xtal_freq(rtl_dev, 0, par)) < 0)
		fprintf(stderr, "rtlsdr_set_xtal_freq (tuner) %d\n", r);
	return r;
}

static int do_set_gain_by_index(uint32_t par)
{
	int r = 0;
	uint32_t count = ntohl(dongle_info.gain_count);
	int *gains;

	if (count < 1 || par >= count)
		return r;

	if ((gains = calloc(count, sizeof(*gains))) != NULL) {
		if ((r = rtlsdr_get_tuner_gains(rtl_dev, gains)) < 0)
			fprintf(stderr, "rtlsdr_get_tuner_gains %d\n", r);
		if ((r = rtlsdr_set_tuner_gain(rtl_dev, gains[par])) < 0)
			fprintf(stderr, "rtlsdr_set_tuner_gain %d\n", r);
		free(gains);
	}

	return r;
}

static int do_set_bias_tee(uint32_t par)
{
	int r;

	if ((r = rtlsdr_set_bias_tee(rtl_dev, enable_biastee = par)) < 0)
		fprintf(stderr, "rtlsdr_set_bias_tee %d\n", r);
	return r;
}

static int do_command(void)
{
	int r;

	/* thread need to be terminated */
	if (!receiver_is_running)
		return -1;

	/* nothing to do */
	if (cmd_buffer.cmd <= CMD_NONE || cmd_buffer.cmd >= CMD_END) {
		cmd_buffer.cmd = CMD_NONE;
		return 0;
	}

	/* process command and send acknowledge */
	fprintf(stderr, "%s %d\n",
		cmd_def[cmd_buffer.cmd].msg, cmd_buffer.par);
	r = (*cmd_def[cmd_buffer.cmd].func)(cmd_buffer.par);
	cmd_buffer.cmd = CMD_NONE;
	cmd_buffer.par = r;

	pthread_cond_signal(&cond);
	return 1;
}

static int do_receive(void)
{
	int r, n;

	if ((r = rtlsdr_read_sync(rtl_dev, rxbuffer, rxbuffer_size, &n)) < 0) {
		fprintf(stderr, "rtlsdr_read_sync %d\n", r);
		return -1;
	}

	if (n < rxbuffer_size) {
		fprintf(stderr, "rtlsdr_read_sync short read (%d/%d)\n",
			n, rxbuffer_size);
		memset(rxbuffer + n, 0x80, rxbuffer_size - n);
	}

	if ((r = send(sockfd, rxbuffer, rxbuffer_size, MSG_NOSIGNAL)) < 0) {
		if (errno == EPIPE)
			return -1;
		else
			fprintf(stderr, "send (rxbuffer) %d\n", r);
	}

	return 0;
}

static void *receiver_thread(__attribute__((unused)) void *arg)
{
	int r, cmd_done;

	/* Reset endpoint before we start reading from it (mandatory) */
	if ((r = rtlsdr_reset_buffer(rtl_dev)) < 0)
		fprintf(stderr, "rtlsdr_reset_buffer %d\n", r);

	while (1) {
		pthread_mutex_lock(&mutex);
		cmd_done = do_command();
		pthread_mutex_unlock(&mutex);

		if (cmd_done < 0)
			break;
		else if (cmd_done > 0)
			continue;

		if (do_receive())
			break;
	}

	pthread_mutex_lock(&mutex);
	receiver_is_running = false;

	/* wake up if send_command() waits pthread_cond_wait() */
	cmd_buffer.cmd = CMD_NONE;
	pthread_cond_signal(&cond);

	pthread_mutex_unlock(&mutex);
	shutdown(sockfd, SHUT_RD); // exit read() at do_command_loop()
	pthread_exit(NULL);
}

static void send_command(struct rtltcp_command *tmp)
{
	pthread_mutex_lock(&mutex);

	if (!receiver_is_running) {
		cmd_buffer.cmd = CMD_NONE;
		cmd_buffer.par = 0;
	} else {
		cmd_buffer.cmd = tmp->cmd;
		cmd_buffer.par = ntohl(tmp->par);

		while (receiver_is_running && cmd_buffer.cmd != CMD_NONE)
			pthread_cond_wait(&cond, &mutex);
	}

	pthread_mutex_unlock(&mutex);
}

/* verbose_device_search() from convenience/convenience.c */
static int search_device(char *s)
{
	int i, device_count, offset;
	char *s2;
	char vendor[256], product[256], serial[256];

	if (!(device_count = rtlsdr_get_device_count())) {
		fprintf(stderr, "No support devices found.\n");
		return -1;
	}
	fprintf(stderr, "Found %d device(s):\n", device_count);

	for (i = 0; i < device_count; i++) {
		rtlsdr_get_device_usb_strings(i, vendor, product, serial);
		fprintf(stderr, "  %d:  %s, %s, SN: %s\n",
			i, vendor, product, serial);
	}
	fprintf(stderr, "\n");

	/* does string look like raw id number */
	i = (int)strtol(s, &s2, 0);
	if (!s2[0] && i >= 0 && i < device_count)
		goto found;

	/* does string exact match a serial */
	for (i = 0; i < device_count; i++) {
		rtlsdr_get_device_usb_strings(i, vendor, product, serial);
		if (!strcmp(s, serial))
			goto found;
	}

	/* does string prefix match a serial */
	for (i = 0; i < device_count; i++) {
		rtlsdr_get_device_usb_strings(i, vendor, product, serial);
		if (!strncmp(s, serial, strlen(s)))
			goto found;
	}

	/* does string suffix match a serial */
	for (i = 0; i < device_count; i++) {
		rtlsdr_get_device_usb_strings(i, vendor, product, serial);
		if ((offset = strlen(serial) - strlen(s)) >= 0 &&
		    !strncmp(s, serial + offset, strlen(s)))
			goto found;
	}

	fprintf(stderr, "No matching devices found.\n");
	return -1;

found:
	fprintf(stderr, "Using device %d: %s\n",
		i, rtlsdr_get_device_name((uint32_t)i));
	return i;
}

static int setup_device(int index)
{
	int r;

	if (index < 0) {
		rtlsdr_close(rtl_dev);
		return 0;
	}

	if ((r = rtlsdr_open(&rtl_dev, index)) < 0) {
		fprintf(stderr, "Failed to open rtlsdr device #%d.\n", index);
		exit(1);
	}
		
	do_set_direct_sampling(direct_sampling);

	if (ppm_error && do_freq_correction(ppm_error) >= 0)
		fprintf(stderr, "Tuner error set to %i ppm.\n", ppm_error);

	do_set_sample_rate(sample_rate);
	do_set_center_freq(frequency);

	if (gain) {
		do_set_gain_mode(1);
		if (do_set_tuner_gain(gain) >= 0) {
			fprintf(stderr, "Tuner gain set to %f dB.\n",
				gain / 10.0);
		}
	} else
		do_set_gain_mode(0);
			
	do_set_bias_tee(enable_biastee);
	if (enable_biastee)
		fprintf(stderr, "activated bias-T on GPIO PIN 0\n");

	memset(&dongle_info, 0, sizeof(dongle_info));
	memcpy(&dongle_info.magic, "RTL0", 4);
	if ((r = rtlsdr_get_tuner_type(rtl_dev)) >= 0)
		dongle_info.type = htonl(r);
	else
		fprintf(stderr, "rtlsdr_get_tuner_type %d\n", r);
	if ((r = rtlsdr_get_tuner_gains(rtl_dev, NULL)) >= 0)
		dongle_info.gain_count = htonl(r);
	else
		fprintf(stderr, "rtlsdr_get_tuner_gains %d\n", r);

	return 0;
}

static bool set_nonblock(int d, bool nonblock)
{
	int flags;

	return ((flags = fcntl(d, F_GETFL)) < 0 ||
		fcntl(d, F_SETFL, nonblock ?
		      (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK)) < 0);
}

static struct addrinfo *acquire_address_info(void)
{
	struct addrinfo hints, *res;
	char tmp[16];

	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_UNSPEC;
	hints.ai_flags = AI_NUMERICSERV;
	hints.ai_socktype = SOCK_STREAM;
	snprintf(tmp, sizeof(tmp), "%d", port);

	return getaddrinfo(addr, tmp, &hints, &res) ? NULL : res;
}

static int wait_for_accept(int *list, int entries)
{
	int i, s = -1;
	struct pollfd *pfd;

	if (entries <= 0 ||
	    (pfd = calloc(sizeof(struct pollfd), entries)) == NULL)
		goto fin0;

	for (i = 0; i < entries; i++) {
		pfd[i].fd = list[i];
		pfd[i].events = POLLIN;
	}

	if (poll(pfd, entries, -1) <= 0)
		goto fin1;

	for (i = 0; i < entries; i++) {
		if (pfd[i].revents & POLLIN) {
			s = list[i];
			break;
		}
	}

fin1:
	free(pfd);
fin0:
	return s;
}

static int open_tcp_server(void)
{
	int i, s, enable = 1, fd = -1;
	int sock[TCP_MAX_SOCKET], numsock;
	struct addrinfo *res, *res0;
	struct sockaddr_storage ss;
	socklen_t ss_len;
	char hostinfo[NI_MAXHOST], portinfo[NI_MAXSERV];

	if ((res0 = acquire_address_info()) == NULL)
		goto fin0;

	numsock = 0;
	for (res = res0; res && numsock < TCP_MAX_SOCKET;
	     res = res->ai_next) {
		if ((s = socket(res->ai_family, res->ai_socktype,
				res->ai_protocol)) < 0)
			continue;

		if (setsockopt(s, SOL_SOCKET, SO_REUSEADDR,
			       &enable, sizeof(enable)) >= 0 &&
		    bind(s, res->ai_addr, res->ai_addrlen) >= 0 &&
		    listen(s, 1) >= 0 && !set_nonblock(s, true)) {
			sock[numsock++] = s;

			hostinfo[0] = portinfo[0] = '\0';
			getnameinfo((struct sockaddr *)res->ai_addr,
				    res->ai_addrlen,
				    hostinfo, sizeof(hostinfo),
				    portinfo, sizeof(portinfo),
				    NI_NUMERICHOST | NI_NUMERICSERV);
			printf("listening... %s %s\n",
			       hostinfo, portinfo);
			continue;
		}

		close(s);
	}

	while (1) {
		if ((s = wait_for_accept(sock, numsock)) < 0)
			break;

		ss_len = sizeof(ss);
		if ((fd = accept(s, (struct sockaddr *)&ss, &ss_len)) < 0)
			continue;

		/* nonblock is inherited from original socket (OpenBSD) */
		if (set_nonblock(fd, false)) {
			close(fd);
			fd = s = -1;
			break;
		}

		hostinfo[0] = portinfo[0] = '\0';
		getnameinfo((struct sockaddr *)&ss, ss_len,
			    hostinfo, sizeof(hostinfo),
			    portinfo, sizeof(portinfo),
			    NI_NUMERICHOST | NI_NUMERICSERV);
		printf("client accepted! %s %s\n", hostinfo, portinfo);
		break;
	}

	for (i = 0; i < numsock; i++)
		close(sock[i]);

	freeaddrinfo(res0);
fin0:
	return fd;
}

static void do_command_loop(void)
{
	int r, receiver_status;
	pthread_t thread;
	struct rtltcp_command cmd;

	if ((r = send(sockfd, &dongle_info, sizeof(dongle_info),
		      MSG_NOSIGNAL)) < sizeof(dongle_info)) {
		fprintf(stderr, "send (dongle_info) %d\n", r);
		goto fin0;
	}

	receiver_is_running = true;
	if ((r = pthread_create(&thread, NULL, receiver_thread, 0))) {
		receiver_is_running = false;
		fprintf(stderr, "pthread_create %d\n", r);
		goto fin0;
	}

	while (1) {
		pthread_mutex_lock(&mutex);
		receiver_status = receiver_is_running;
		pthread_mutex_unlock(&mutex);

		if (!receiver_status)
			break;
		
		if ((r = recv(sockfd, &cmd, sizeof(cmd),
			      MSG_WAITALL)) < sizeof(cmd)) {
			fprintf(stderr, "read %d\n", r);
			break;
		}
		
		send_command(&cmd);
	}

	pthread_mutex_lock(&mutex);
	receiver_is_running = false;
	pthread_mutex_unlock(&mutex);
	pthread_join(thread, NULL);
fin0:
	return;
}

static void do_main(void)
{
	if ((rxbuffer = malloc(rxbuffer_size)) == NULL) {
		fprintf(stderr, "malloc NULL\n");
		return;
	}

	setup_device(device_index);
	pthread_mutex_init(&mutex, NULL);
	pthread_cond_init(&cond, NULL);

	while (1) {
		sockfd = open_tcp_server();
		do_command_loop();
		close(sockfd);
	}

	pthread_cond_destroy(&cond);
	pthread_mutex_destroy(&mutex);
	setup_device(-1);
	free(rxbuffer);
}

static void usage(void)
{
	printf("rtl_tcp_sync, an I/Q spectrum server for RTL2832 based DVB-T receivers\n\n");
	printf("Usage:	[-a listen address]\n");
	printf("	[-p listen port (default: %d)]\n", DEFAULT_PORT);
	printf("	[-f frequency to tune to [Hz]]\n");
	printf("	[-g gain (default: 0 for auto)]\n");
	printf("	[-s samplerate in Hz (default: %d Hz)]\n",
	       DEFAULT_SAMPLE_RATE);
	printf("	[-b size of buffer (default: %d kB)]\n",
	       DEFAULT_BUFFER_SIZE / 1024);
	printf("	[-d device index or serial (default: 0)]\n");
	printf("	[-P ppm_error (default: 0)]\n");
	printf("	[-T enable bias-T on GPIO PIN 0 (works for rtl-sdr.com v3 dongles)]\n");
	printf("	[-D enable direct sampling (default: off)]\n");
}

/* atofs() from convenience/convenience.c */
static double atofs(char *s)
{
	int len = strlen(s);
	char last;
	double v = 1.0;
	
	if (!len)
		return 0.0;

	last = s[len - 1];
	s[len - 1] = '\0';
	switch (last) {
	case 'G':
	case 'g':
		v *= 1000;
		/*FALLTHROUGH*/
	case 'M':
	case 'm':
		v *= 1000;
		/*FALLTHROUGH*/
	case 'K':
	case 'k':
		v *= 1000;
		v *= atof(s);
		s[len - 1] = last;
		return v;
	}

	s[len - 1] = last;
	return atof(s);
}

int main(int argc, char *argv[])
{
	int opt;
	char *dev = NULL;

	while ((opt = getopt(argc, argv, "d:f:g:s:a:p:b:P:TD:")) != -1) {
		switch (opt) {
		case 'd':
			dev = optarg;
			break;
		case 'f':
			frequency = (uint32_t)atofs(optarg);
			break;
		case 'g':
			gain = (int)(atof(optarg) * 10); /* tenths of a dB */
			break;
		case 's':
			sample_rate = (uint32_t)atofs(optarg);
			break;
		case 'a':
			if (strlen(optarg)) addr = optarg;
			break;
		case 'p':
			port = atoi(optarg);
			break;
		case 'b':
			rxbuffer_size = atoi(optarg) * 1024;
			break;
		case 'P':
			ppm_error = atoi(optarg);
			break;
		case 'T':
			enable_biastee = 1;
			break;
		case 'D':
			direct_sampling = atoi(optarg);
			break;
		default:
			usage();
			exit(1);
		}
	}

	if (argc < optind) {
		usage();
		exit(1);
	}

	if ((device_index = search_device((dev == NULL) ? "0" : dev)) < 0)
		exit(1);

	do_main();

	printf("bye!\n");
	return 0;
}
