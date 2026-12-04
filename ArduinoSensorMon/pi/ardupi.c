#include <limits.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include "wiringPi.h"
#include "wiringPiI2C.h"
#include "requests.h"

#define VERSION 1.0
//#define PRINT_I2C
//#define PRINT_SENSOR

//#define LOG_FILE_FOLDER "/home/pi/logs/"
//#define ERROR_LOG		"error.txt"
#define ERROR_LOG		stdout
//#define LAST_SUMP_DATA_FILE	"/var/tmp/sump_info.txt"
//#define LAST_TEMP_HUMIDITY_FILE	"/var/tmp/temp_humidity.txt"
#define LAST_SUMP_DATA_FILE	"/var/www/html/rt_stats/sump_info.txt"
#define LAST_TEMP_HUMIDITY_FILE	"/var/www/html/rt_stats/temp_humidity.txt"
#define TEMP_HUMIDITY_LOG	"temp_humidity.txt"
#define DISTANCE_LOG		"sump_distance.txt"
#define SUMP_CYCLE_STAT_FILE	"sump_cycle_stat.txt"

#ifdef PRINT_I2C 
#define printI2C(ARGS...) printf(ARGS)
#else
#define printI2C(ARGS...) do {} while (0)
#endif 
#ifdef PRINT_SENSOR 
#define printSensor(ARGS...) printf(ARGS)
#else
#define printSensor(ARGS...) do {} while (0)
#endif 

#define DISTANCE_INTERVAL	1
#define DISTANCE_LOG_INTERVAL	5
#define CURRENT_INTERVAL	1
#define TEMP_HUMIDITY_INTERVAL 60
#define TEMP_HUMIDITY_RETRY_INTERVAL 5
#define TEMP_HUMIDITY_MAX_RETRIES 5
#define TEMP_HUMIDITY_SCHEDULER_INTERVAL 1

#define START_BYTE      0xBD
#define LOOP_BACK_BYTE  0xDB

#define SENSOR  0x01 
#define READ    0x01
#define ENABLE_TIMER  0x03
#define DISABLE_TIMER   0x04
#define SET_ALARM_THRESHOLD 0x6
#define GET_EVENT		2

#define GET_DISTANCE		3
#define GET_TEMP_HUMIDITY	4
#define GET_CURRENT		5 
#define INIT    6
#define EVENT           0x02
#define LOOPBACK        0x03

#define CURRENTPROBE    0x01
#define DISTSENSOR1     0x02
#define TEMP_HUMIDITY   0x03
#define USE_CS          (1 << 0)
#define REQUEST_REPLY   (1 << 1)
/*
   1) DONE  next step: because of issues I'm having, will add interrupt pin that stays high when arduino has data available
   add simple wrapper that does not read unless pin is high, wait in 1ms loop until byte available
   can later change to interrupt
   2) DONE use timer to grab data from sensors via read command 

   DONE set up arduino interrupt to perform get event upon interrupt   change to level?
   working, but what I DO NOT like:
   FIXED I think...I have to wait 1s between commands. if I do this, seems ok, but I hate it
   FIXED I changed to poll I want to change to be interrupted whenever a byte is available, going to move forward with it like it is though

   add reset to arduino when program starts. need to add PIO

   DONE send threshold commands automatically
   DONE enable sensor polling automatically
   DONE periodically read all sensors
   tie into main program
   DONE   save off data to file
   publish web page with data
   make work with 128x64 display
   change errors to log to file
 */
/* recall that wiring pi gpio's are strange. remember to run "gpio readall" to get the wiringpi designated pio */
#define ARDUINO_INT_PIO	7 // gpio 4 according to pinout
#define ARDUINO_I2C_READY 0 // gpio 17 according to pinout

#define SENSOR_TO_BOTTOM_OF_WELL_INCHES 34

char *logFolder; 
char *emailAddressTo=NULL;
char *emailAddressFrom=NULL;
int arduinoI2Cfd;
int GetEvent(void);
void UpdateSumpStats(void);
int SendCmd(const char command, const char subcommand, const char type,
		const char *dataBuf, const int dataSize);
int setupAlarmThresholds(void);
int getResponse(char *buf, int bufSize);
uint64_t sumpRunTime_ms=0;
uint64_t sumpRunCycles=0;
struct request_list reqList;
// jwd move timer stuff to different file
uint8_t sequenceID=0;
int verbose=1; // jwd change me
/*
   for saving samples, combine sump distance with pump data. i.e.:
   <time> <water height> <sump cycle count> <sump total run time>
   log on: predetermined interval and alarm for either dist or pump on
   for temp/humidity:
   <time> <temperature in F> <humidity>

 */

int sendmail(const char *to, const char *from, const char *subject, const char *message) {
	int retval = -1;
	static int warn_once=0;
	FILE *mailpipe;

	if (!to && !from)
		return 0;

	if (!to || !from) {
		if (!warn_once) {
			printf("Error: must specify email \"to\" and \"from\" addresses\n");
			warn_once=1;
		}
	}

	else if ((mailpipe = popen("/usr/lib/sendmail -t", "w")) != NULL) {
		fprintf(mailpipe, "To: %s\n", to);
		fprintf(mailpipe, "From: %s\n", from);
		fprintf(mailpipe, "Subject: %s\n\n", subject);
		fwrite(message, 1, strlen(message), mailpipe);
		fwrite(".\n", 1, 2, mailpipe);
		pclose(mailpipe);
		retval = 0;
	}
	if (verbose) printf("email: %s %s\n",subject,message);

	return retval;
}

/*
 * Write the complete buffer, retrying interrupted
 * system calls and handling partial writes.
 */
static int write_all(int fd, const char *buf, size_t length)
{
    while (length > 0) {
        ssize_t written = write(fd, buf, length);

        if (written < 0) {
            if (errno == EINTR)
                continue;

            return -1;
        }

        if (written == 0) {
            errno = EIO;
            return -1;
        }

        buf += written;
        length -= (size_t)written;
    }

    return 0;
}

/*
 * Replace a live statistics file atomically.
 * Temporary file must reside on the same filesystem.
 */
static int replace_live_file(const char *fileName,
                             const char *buf,
                             size_t length)
{
    char temporary[256];
    int fd;
    int rc;
    int result = -1;

    if (!fileName || !fileName[0] || !buf)
        return -1;

    rc = snprintf(temporary, sizeof(temporary),
                  "%s.tmp.XXXXXX", fileName);

    if (rc < 0 || (size_t)rc >= sizeof(temporary))
        return -1;

    fd = mkstemp(temporary);

    if (fd < 0)
        return -1;

    if (fchmod(fd, 0644) == 0 &&
        write_all(fd, buf, length) == 0)
        result = 0;

    if (close(fd) < 0)
        result = -1;

    if (result == 0 &&
        rename(temporary, fileName) < 0)
        result = -1;

    if (result < 0)
        unlink(temporary);

    return result;
}

char * FormatTime(const time_t time, char *timeStr,
                  const int bufsize)
{
    struct tm info;

    if (!timeStr || bufsize <= 0)
        return NULL;

    if (!localtime_r(&time, &info) ||
        strftime(timeStr, bufsize,
                 "%Y-%m-%d %H:%M:%S", &info) == 0)
        return NULL;

    return timeStr;
}

char * FormatDate(const time_t time, char *dateStr,
                  const int bufsize)
{
    struct tm info;

    if (!dateStr || bufsize <= 0)
        return NULL;

    if (!localtime_r(&time, &info) ||
        strftime(dateStr, bufsize,
                 "%Y-%m-%d", &info) == 0)
        return NULL;

    return dateStr;
}

/*
 * Join a directory and a relative path component.
 * Destination must not overlap either input string.
 * Return 0 on success or -1 on invalid input/truncation.
 */
static int join_path(char *dest, size_t capacity,
                     const char *base, const char *component)
{
    size_t baseLength;
    int length;

    if (dest == NULL || capacity == 0)
        return -1;

    dest[0] = '\0';

    if (base == NULL || component == NULL ||
        base[0] == '\0' || component[0] == '\0' ||
        component[0] == '/')
        return -1;

    baseLength = strlen(base);

    length = snprintf(dest, capacity, "%s%s%s",
                      base,
                      base[baseLength - 1] == '/' ? "" : "/",
                      component);

    if (length < 0 || (size_t)length >= capacity) {
        dest[0] = '\0';
        return -1;
    }

    return 0;
}

int SaveSample(const time_t time, char *buf,
               unsigned int bufSize,
               char *basePath, char *fileName)
{
    int fd;
    int length;
    int result;
    char buffer[256];
    char timeBuf[32];
    char dateBuf[11];
    char dailyDirectory[128];
    char fullLogFileName[128];
    struct stat st;

    if (!buf || bufSize == 0 ||
        bufSize >= sizeof(buffer) ||
        memchr(buf, '\0', bufSize) != NULL) {
        fprintf(stderr, "Invalid log record length\n");
        return -1;
    }

    if (!FormatDate(time, dateBuf, sizeof(dateBuf)) ||
        !FormatTime(time, timeBuf, sizeof(timeBuf))) {
        fprintf(stderr, "Error formatting log timestamp\n");
        return -1;
    }

    length = snprintf(buffer, sizeof(buffer),
                      "%s %.*s", timeBuf,
                      (int)bufSize, buf);

    if (length < 0 || (size_t)length >= sizeof(buffer)) {
        fprintf(stderr, "Log record exceeds buffer capacity\n");
        return -1;
    }

    if (join_path(dailyDirectory, sizeof(dailyDirectory),
                  basePath, dateBuf) < 0 ||
        join_path(fullLogFileName, sizeof(fullLogFileName),
                  dailyDirectory, fileName) < 0) {
        fprintf(stderr, "Error constructing log path\n");
        return -1;
    }

    if (stat(dailyDirectory, &st) < 0) {
        if (mkdir(dailyDirectory, 0777) < 0 &&
            errno != EEXIST) {
            perror("Creating daily log directory");
            return -1;
        }
    }
    else if (!S_ISDIR(st.st_mode)) {
        fprintf(stderr, "Log path is not a directory\n");
        return -1;
    }

    fd = open(fullLogFileName,
              O_WRONLY | O_CREAT | O_APPEND, 0644);

    if (fd < 0) {
        perror("Opening historical log");
        return -1;
    }

    result = write_all(fd, buffer, (size_t)length);

    if (close(fd) < 0)
        result = -1;

    if (result < 0) {
        fprintf(stderr, "Error writing historical log: %s\n",
                fullLogFileName);
        return -1;
    }

    return length;
}

void err_abort(int status, char* message) {
	fprintf(stderr, "%s\n", message);
	exit(status);
}

void errno_abort(char* message) {
	perror(message);
	exit(EXIT_FAILURE);
}

void current_thread(union sigval arg) {
	(void)arg;
	add_unique_request(&reqList, GET_CURRENT);
}
void distance_thread(union sigval arg) {
	(void)arg;
	add_unique_request(&reqList, GET_DISTANCE);
}
void temp_humidity_thread(union sigval arg) {
	(void)arg;
	add_unique_request(&reqList, GET_TEMP_HUMIDITY);
}

void create_timer(unsigned i,
                  void (*func)(union sigval arg))
{
    timer_t timer_id;
    struct itimerspec ts = {0};
    struct sigevent se = {0};

    if (i == 0 || func == NULL)
        err_abort(EXIT_FAILURE, "Invalid timer configuration");

    se.sigev_notify = SIGEV_THREAD;
    se.sigev_value.sival_ptr = NULL;
    se.sigev_notify_function = func;
    se.sigev_notify_attributes = NULL;

    ts.it_value.tv_sec = i;
    ts.it_interval.tv_sec = i;

    if (timer_create(CLOCK_MONOTONIC, &se, &timer_id) < 0)
        errno_abort("Create timer");

    if (timer_settime(timer_id, 0, &ts, NULL) < 0) {
        int saved_errno = errno;
        timer_delete(timer_id);
        errno = saved_errno;
        errno_abort("Set timer");
    }
}

void arduinoInterrupt(void) {
	add_request(&reqList, GET_EVENT);
}

int i2cWriteBlock(char *buf, int bytesToWrite, const int fd)
{
    int i;
    int rc;

    if (fd < 0 || bytesToWrite < 0 ||
        (bytesToWrite > 0 && buf == NULL)) {
        errno = EINVAL;
        return -1;
    }

    for (i = 0; i < bytesToWrite; i++) {
        rc = wiringPiI2CWrite(fd, (uint8_t)buf[i]);

        if (rc < 0) {
            fprintf(stderr,
                    "I2C write failed at byte %d of %d\n",
                    i, bytesToWrite);
            return rc;
        }

        printI2C("%02x@", (unsigned int)(uint8_t)buf[i]);
    }

    printI2C("\n");

    return bytesToWrite;
}

char xor_cs(char *buf, int size)
{
    uint8_t cs = 0;
    int i;

    for (i = 0; i < size; i++)
        cs ^= (uint8_t)buf[i];

    return (char)cs;
}

int getArduinoI2Cdata(char *buf, int size, const int fd) {
	int rc=0, bytesRead = 0;
	int retryCount=0;
#define MAX_RETRY 500	
	while (size && (rc >= 0) && (retryCount < MAX_RETRY)) {
		if(!digitalRead(ARDUINO_I2C_READY)) {
			retryCount++;
			usleep(2000); // wait 2ms for more data
		}
		else if((size--) && ((rc=wiringPiI2CRead(fd)) >= 0)) {
			*buf++ = (char)rc;
			printI2C("*%02x",rc);
			bytesRead++;
			retryCount=0;
		}
	}

	if (retryCount >= MAX_RETRY) {
		printf("I2c Error: timed out waiting for data ready\n");
		rc = -2;
	} else if (rc < 0) {
		printf("Error reading from I2C device. rc = %d %s\n",rc,strerror(errno));
	}
	else if (rc >= 0) {
		rc = bytesRead;
	}
	return rc;
}

/*
 * Decode big-endian Arduino protocol values.
 * Convert each byte before performing integer arithmetic.
 */
static uint16_t decode_u16_be(const char *buf)
{
    return (uint16_t)(
        ((uint16_t)(uint8_t)buf[0] << 8) |
         (uint16_t)(uint8_t)buf[1]
    );
}

static int16_t decode_i16_be(const char *buf)
{
    uint16_t value = decode_u16_be(buf);

    if (value <= INT16_MAX)
        return (int16_t)value;

    return (int16_t)((int32_t)value - 65536);
}

static uint32_t decode_u32_be(const char *buf)
{
    return ((uint32_t)(uint8_t)buf[0] << 24) |
           ((uint32_t)(uint8_t)buf[1] << 16) |
           ((uint32_t)(uint8_t)buf[2] << 8)  |
            (uint32_t)(uint8_t)buf[3];
}


/*
 * Apply one completed pump event without allowing
 * either lifetime counter to wrap.
 *
 * Both counters remain unchanged on overflow.
 */
static int accumulate_sump_event(uint64_t *cycles,
                                 uint64_t *runtime,
                                 uint32_t duration)
{
    if (*cycles == UINT64_MAX ||
        *runtime > UINT64_MAX - (uint64_t)duration)
        return -1;

    *cycles += UINT64_C(1);
    *runtime += (uint64_t)duration;

    return 0;
}

/* Called by the serialized sensor request handler. */
static void SavePeriodicWaterSample(char *buf, unsigned int size)
{
    static int initialized;
    static time_t last_slot;
    static uint64_t last_cycles;
    static uint64_t last_runtime;
    struct timespec now;

    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        SaveSample(time(NULL), buf, size, logFolder, DISTANCE_LOG);
        return;
    }

    time_t slot = now.tv_sec / DISTANCE_LOG_INTERVAL;
    if (initialized && slot == last_slot &&
        sumpRunCycles == last_cycles && sumpRunTime_ms == last_runtime) {
        return;
    }

    if (SaveSample(time(NULL), buf, size, logFolder, DISTANCE_LOG) > 0) {
        initialized = 1;
        last_slot = slot;
        last_cycles = sumpRunCycles;
        last_runtime = sumpRunTime_ms;
    }
}

static int format_sump_record(char *buf,
                              size_t capacity,
                              double waterHeight,
                              uint64_t runtime_ms,
                              uint64_t cycles)
{
    uint64_t seconds;
    unsigned int hundredths;
    int length;

    if (buf == NULL || capacity == 0)
        return -1;

    /*
     * Round milliseconds to hundredths without
     * overflowing the original 64-bit counter.
     */
    seconds = runtime_ms / UINT64_C(1000);

    hundredths = (unsigned int)
        ((runtime_ms % UINT64_C(1000) + 5) / 10);

    if (hundredths == 100) {
        seconds++;
        hundredths = 0;
    }

    length = snprintf(
        buf, capacity,
        "water height: %.2f\" sump run time: "
        "%" PRIu64 ".%02us sump cycles: %" PRIu64 "\n",
        waterHeight, seconds, hundredths, cycles);

    if (length < 0 || (size_t)length >= capacity) {
        buf[0] = '\0';
        return -1;
    }

    return length;
}

int GetEvent(void) {
	int rc;
	char getEvent[]={(char)START_BYTE,(char)sequenceID++,1,EVENT,0};
	char rspBuf[32]; // jwd fixme

	getEvent[sizeof(getEvent)-1]= xor_cs(getEvent,sizeof(getEvent)-1);
	rc = i2cWriteBlock(getEvent, sizeof(getEvent), arduinoI2Cfd);

    if (rc != (int)sizeof(getEvent)) {
        fprintf(stderr, "Event request transmission failed\n");
        return -1;
    }

	if (rc >=0) {
		rc = getResponse(rspBuf, sizeof(rspBuf));

		if (rc >= 0) {
            if (rc < 3) {
                printf("Event payload too short: %d bytes\n", rc);
                return -1;
            }

            if (rspBuf[2] == DISTSENSOR1) {
                if (rc < 5) {
                    printf("Distance event payload too short: %d bytes\n", rc);
                    return -1;
                }
				int strSize;
				char buf[128];
				int distance = decode_u16_be(&rspBuf[3]);
				float waterHeight;

				// sensor measures distance to water. convert to height from bottom of well
				waterHeight = SENSOR_TO_BOTTOM_OF_WELL_INCHES - (float)distance/100.0; 
				strSize = format_sump_record(buf, sizeof(buf),
                        waterHeight, sumpRunTime_ms, sumpRunCycles);
				if (strSize < 0 || (size_t)strSize >= sizeof(buf)) {
				    fprintf(stderr, "Sensor record formatting failed\n");
				    return -1;
				}
				printSensor("%s",buf);
				SaveSample(time(NULL),buf,strSize,logFolder,DISTANCE_LOG);
				sendmail(emailAddressTo,emailAddressFrom,"Sump Monitor WARNING!!\n",buf);
			}
			else if (rspBuf[2] == CURRENTPROBE) {
                if (rc < 7) {
                    printf("Current event payload too short: %d bytes\n", rc);
                    return -1;
                }
				uint32_t time_on = decode_u32_be(&rspBuf[3]);
				// jwd grab timestamp here to indicate "last time ran"
				if (accumulate_sump_event(&sumpRunCycles,
				                          &sumpRunTime_ms,
				                          time_on) < 0) {
				    fprintf(stderr, "Lifetime sump counter overflow\n");
				    return -1;
				}
				printSensor("sump on: %" PRIu32 "ms total: %" PRIu64 "ms sump cycle count: %" PRIu64 "\n",time_on,sumpRunTime_ms,sumpRunCycles);
				UpdateSumpStats();
			}
		}
	}
	return rc;
}

int writeToTempFile(char *buf, char *fileName)
{
    char timeBuf[32];
    char record[256];
    int length;

    if (!buf || !fileName)
        return -1;

    if (!FormatTime(time(NULL), timeBuf, sizeof(timeBuf)))
        return -1;

    length = snprintf(record, sizeof(record),
                      "%s %s", timeBuf, buf);

    if (length < 0 || (size_t)length >= sizeof(record)) {
        fprintf(stderr, "Live statistics record too long\n");
        return -1;
    }

    if (replace_live_file(fileName, record,
                          (size_t)length) < 0) {
        fprintf(stderr, "Error updating live file: %s\n",
                fileName);
        return -1;
    }

    return 0;
}

int ReadSensorData(int sensorID) {
	int rc=0;
	char rspBuf[32]; // jwd fixme

	if ((rc=SendCmd(SENSOR,READ,sensorID,0,0)) < 0) {
		printf("Error sending read for sensor: %d\n",sensorID);
	}
	else if ((rc=getResponse(rspBuf, sizeof(rspBuf)))< 0) {
		printf("Error reading response for sensor: %d\n",sensorID);
	}
	else {
		/* parse sensor specific data here or send to caller? maybe send to caller and do interesting stuff there*/
        int minimumSize;

        switch (sensorID) {
            case DISTSENSOR1:
            case CURRENTPROBE:
                minimumSize = 5;
                break;

            case TEMP_HUMIDITY:
                minimumSize = 7;
                break;

            default:
                printf("Invalid sensor ID: %d\n", sensorID);
                return -1;
        }

        if (rc < minimumSize) {
            printf("Sensor %d payload too short: expected at least %d, received %d\n",
                   sensorID, minimumSize, rc);
            return -1;
        }

		switch(sensorID) {
			case DISTSENSOR1:
				{
					int strSize;
					char buf[128];
					int distance = decode_u16_be(&rspBuf[3]);
					float waterHeight;
					// sensor measures distance to water. convert to height from bottom of well
					waterHeight = SENSOR_TO_BOTTOM_OF_WELL_INCHES - (float)distance/100.0; 
					strSize = format_sump_record(buf, sizeof(buf),
                        waterHeight, sumpRunTime_ms, sumpRunCycles);
					if (strSize < 0 || (size_t)strSize >= sizeof(buf)) {
					    fprintf(stderr, "Sensor record formatting failed\n");
					    return -1;
					}
					printSensor("%s",buf);
					SavePeriodicWaterSample(buf, strSize);

					writeToTempFile(buf, LAST_SUMP_DATA_FILE);
				}	
				break;
			case CURRENTPROBE:
				{
					#ifdef PRINT_SENSOR
					int current = decode_u16_be(&rspBuf[3]);
					printSensor("sump current: %dmA\n",current);
					#endif
				}
				break;
			case TEMP_HUMIDITY:
				{
					int strSize;
					char buf[128];
					float temperature = decode_i16_be(&rspBuf[3])/100.0;
					float humidity = decode_i16_be(&rspBuf[5])/100.0;

					if ((humidity == 0.0) && (temperature == 0.)) {
						printf("error reading temp/humidty sensor, discard value\n");
						rc = -1;
						break;
					}
					strSize=snprintf(buf,sizeof(buf),"temperature: %.2fF humidity: %.2f%%\n",
							temperature,humidity);
					if (strSize < 0 || (size_t)strSize >= sizeof(buf)) {
					    fprintf(stderr, "Sensor record formatting failed\n");
					    return -1;
					}
					printSensor("%s",buf);
					SaveSample(time(NULL),buf,strSize,logFolder,TEMP_HUMIDITY_LOG);
					writeToTempFile(buf, LAST_TEMP_HUMIDITY_FILE);
				}	
				break;
			default:
				break;
		}
	}
	return rc;
}

int getResponse(char *buf, int bufSize) {
    int rc;
    unsigned char dataSize, rxCS, SB, rxSequenceID;
    unsigned char calcCS;
    int i;

    if (buf == NULL || bufSize <= 0) {
        printf("Invalid response buffer\n");
        return -1;
    }

    /* Validate start byte. */
    rc = getArduinoI2Cdata((char *)&SB, 1, arduinoI2Cfd);
    if (rc != 1) {
        printf("Error reading start byte: rc = %d\n", rc);
        return -1;
    }

    if (SB != START_BYTE) {
        printf("Invalid start byte: expected 0x%02x, received 0x%02x\n",
               (unsigned int)START_BYTE, (unsigned int)SB);
        return -1;
    }

    /* Read sequence ID. */
    rc = getArduinoI2Cdata((char *)&rxSequenceID, 1, arduinoI2Cfd);
    if (rc != 1) {
        printf("Error reading sequence ID: rc = %d\n", rc);
        return -1;
    }

    /* Read and validate payload length. */
    rc = getArduinoI2Cdata((char *)&dataSize, 1, arduinoI2Cfd);
    if (rc != 1) {
        printf("Error reading payload length: rc = %d\n", rc);
        return -1;
    }

    if (dataSize == 0 || dataSize > bufSize) {
        printf("Invalid payload length: %u, buffer capacity: %d\n",
               (unsigned int)dataSize, bufSize);
        return -1;
    }

    /* Require a complete payload. */
    rc = getArduinoI2Cdata(buf, dataSize, arduinoI2Cfd);
    if (rc != dataSize) {
        printf("Incomplete payload: expected %u, received %d\n",
               (unsigned int)dataSize, rc);
        return -1;
    }

    /* Read checksum. */
    rc = getArduinoI2Cdata((char *)&rxCS, 1, arduinoI2Cfd);
    if (rc != 1) {
        printf("Error reading checksum: rc = %d\n", rc);
        return -1;
    }

    /* Validate checksum using unsigned protocol bytes. */
    calcCS = START_BYTE ^ dataSize ^ rxSequenceID;

    for (i = 0; i < dataSize; i++) {
        calcCS ^= (unsigned char)buf[i];
    }

    if (calcCS != rxCS) {
        printf("Bad checksum: expected 0x%02x, received 0x%02x\n",
               (unsigned int)calcCS, (unsigned int)rxCS);
        return -2;
    }

    return dataSize;
}

int SendCmd(const char command,
            const char subcommand,
            const char type,
            const char *dataBuf,
            const int dataSize)
{
    /*
     * Packet:
     * start, sequence, payload length,
     * command, subcommand, type, data, checksum.
     *
     * Payload length is one byte and includes
     * command, subcommand and type.
     */
    char sendBuf[UINT8_MAX + 4];
    int sendBufSize;
    int rc;

    if (dataSize < 0 ||
        dataSize > UINT8_MAX - 3 ||
        (dataSize > 0 && dataBuf == NULL)) {
        fprintf(stderr, "Invalid command payload\n");
        return -1;
    }

    sendBufSize = 7 + dataSize;

    sendBuf[0] = (char)START_BYTE;
    sendBuf[1] = (char)sequenceID++;
    sendBuf[2] = (char)(3 + dataSize);
    sendBuf[3] = command;
    sendBuf[4] = subcommand;
    sendBuf[5] = type;

    if (dataSize > 0)
        memcpy(&sendBuf[6], dataBuf, (size_t)dataSize);

    sendBuf[sendBufSize - 1] =
        xor_cs(sendBuf, sendBufSize - 1);

    rc = i2cWriteBlock(sendBuf, sendBufSize, arduinoI2Cfd);

    if (rc != sendBufSize) {
        fprintf(stderr,
                "Command transmission failed: %d of %d bytes\n",
                rc, sendBufSize);
        return -1;
    }

    return rc;
}

int EnableSensor(int sensorID, int timerDuration_ms)
{
    char timerBufTime[2];

    if (sensorID < 0 || sensorID > UINT8_MAX ||
        timerDuration_ms < 0 ||
        timerDuration_ms > UINT16_MAX) {
        fprintf(stderr, "Invalid sensor timer configuration\n");
        return -1;
    }

    timerBufTime[0] =
        (char)((uint16_t)timerDuration_ms >> 8);
    timerBufTime[1] =
        (char)((uint16_t)timerDuration_ms & 0xFF);

    return SendCmd(SENSOR, ENABLE_TIMER, (char)sensorID,
                   timerBufTime, sizeof(timerBufTime));
}
int StopSensor(int sensorID) {
	return 	SendCmd(SENSOR,DISABLE_TIMER,sensorID,0,0); 	
}

int initSensors(void)
{
    if (setupAlarmThresholds() < 0) {
        fprintf(stderr,
                "Current probe threshold transmission failed\n");
        return -1;
    }

    if (EnableSensor(DISTSENSOR1, 710) < 0) {
        fprintf(stderr,
                "Distance sensor timer transmission failed\n");
        return -1;
    }

    usleep(250000);

    if (EnableSensor(CURRENTPROBE, 200) < 0) {
        fprintf(stderr,
                "Current probe timer transmission failed\n");
        return -1;
    }

    usleep(250000);

    printf("Sensor configuration commands transmitted\n");

    return 0;
}

/*
 * Process pending Arduino events with a bounded attempt budget.
 * Return control to the request queue even if the interrupt
 * remains asserted.
 */
#define EVENT_ATTEMPT_MAX 5

static void processPendingEvents(void)
{
    int attempts = 0;

    while (attempts < EVENT_ATTEMPT_MAX &&
           digitalRead(ARDUINO_INT_PIO) == 1) {
        attempts++;

        if (GetEvent() < 0) {
            printf("Retry get event: attempt %d of %d\n",
                   attempts, EVENT_ATTEMPT_MAX);
            usleep(10000);
        }
    }

    if (digitalRead(ARDUINO_INT_PIO) == 1) {
        printf("Arduino interrupt remains asserted after "
               "%d event attempts\n", attempts);
    }
}

/*
 * Temperature/humidity scheduling state.
 *
 * Accessed only by the single request worker.
 * Timer callbacks enqueue requests but never
 * access this state or communicate with Arduino.
 */
static struct timespec environmentDeadline;
static unsigned int environmentRetries;
static int environmentScheduleInitialized;

static int environment_due(
    const struct timespec *now,
    const struct timespec *deadline)
{
    return now->tv_sec > deadline->tv_sec ||
           (now->tv_sec == deadline->tv_sec &&
            now->tv_nsec >= deadline->tv_nsec);
}

static void schedule_environment(
    const struct timespec *now,
    unsigned int delay)
{
    environmentDeadline = *now;
    environmentDeadline.tv_sec += delay;
}

static void processEnvironmentRequest(void)
{
    struct timespec now;
    int rc;

    if (clock_gettime(CLOCK_MONOTONIC, &now) < 0) {
        perror("Temperature/humidity scheduling clock");
        return;
    }

    if (!environmentScheduleInitialized) {
        environmentScheduleInitialized = 1;
        environmentRetries = 0;
        schedule_environment(
            &now, TEMP_HUMIDITY_INTERVAL);
        return;
    }

    if (!environment_due(&now, &environmentDeadline))
        return;

    rc = ReadSensorData(TEMP_HUMIDITY);

    /*
     * Measure the delay from transaction completion,
     * not from the original request or timer tick.
     */
    if (clock_gettime(CLOCK_MONOTONIC, &now) < 0)
        errno_abort("Temperature/humidity scheduling clock");

    if (rc >= 0) {
        environmentRetries = 0;
        schedule_environment(
            &now, TEMP_HUMIDITY_INTERVAL);
    }
    else if (environmentRetries <
             TEMP_HUMIDITY_MAX_RETRIES) {
        environmentRetries++;

        fprintf(stderr,
                "Temperature/humidity read failed; "
                "retry %u of %u scheduled in %u seconds\n",
                environmentRetries,
                (unsigned int)TEMP_HUMIDITY_MAX_RETRIES,
                (unsigned int)TEMP_HUMIDITY_RETRY_INTERVAL);

        schedule_environment(
            &now, TEMP_HUMIDITY_RETRY_INTERVAL);
    }
    else {
        fprintf(stderr,
                "Temperature/humidity retries exhausted; "
                "next poll in %u seconds\n",
                (unsigned int)TEMP_HUMIDITY_INTERVAL);

        environmentRetries = 0;
        schedule_environment(
            &now, TEMP_HUMIDITY_INTERVAL);
    }
}

void handle_event(struct request* a_request)
{
	int retryCounter=0;
#define RETRY_MAX 5
	if (!a_request) {
		printf("no valid request\n");
	}
	else {
		switch (a_request->number){
			case INIT:
				if (initSensors() < 0) {
                    fprintf(stderr,
                            "Sensor initialization failed\n");
                    exit(EXIT_FAILURE);
                }
				break;
			case GET_EVENT:
				processPendingEvents();
				break;
			case GET_DISTANCE:
				/* Recover events without a new rising edge. */
				if (digitalRead(ARDUINO_INT_PIO) == 1)
					processPendingEvents();
				while ((retryCounter++ < RETRY_MAX) && (ReadSensorData(DISTSENSOR1)<0)) {
					printf("retry get distance retry: %d\n",retryCounter);
					usleep(10000);
				}
				break;
			case GET_TEMP_HUMIDITY:
                processEnvironmentRequest();
                break;
            case GET_CURRENT:
				while ((retryCounter++ < RETRY_MAX) && (ReadSensorData(CURRENTPROBE)<0)) {
					printf("retry get current retry: %d\n",retryCounter);
					usleep(10000);
				}
				break;
			default:
				printf("Not a valid event\n");
				break;
		}
	}
}
#define SUMP_CYCLE_FIELD	"sump_cycle"
#define SUMP_TIME_FIELD		"sump_run_time"
/*
 * Do not overwrite persistent statistics if their
 * original contents could not be loaded safely.
 */
static int sumpStatsWritable = 0;

/*
 * Parse one named unsigned decimal counter.
 * Reject signs, overflow and unexpected trailing data.
 */
static int parse_counter_line(const char *line,
                              const char *field,
                              uint64_t *value)
{
    size_t fieldLength = strlen(field);
    const char *p;
    char *end;
    uintmax_t parsed;

    if (strncmp(line, field, fieldLength) != 0 ||
        line[fieldLength] != ':')
        return -1;

    p = line + fieldLength + 1;

    while (*p == ' ' || *p == '\t')
        p++;

    if (*p < '0' || *p > '9')
        return -1;

    errno = 0;
    parsed = strtoumax(p, &end, 10);

    if (errno == ERANGE || end == p || parsed > UINT64_MAX)
        return -1;

    while (*end == ' ' || *end == '\t' ||
           *end == '\r' || *end == '\n')
        end++;

    if (*end != '\0')
        return -1;

    *value = (uint64_t)parsed;
    return 0;
}

/*
 * Load both counters as a single logical record.
 *
 * Return:
 *   0: valid counter file
 *   1: file does not exist
 *  -1: invalid file or read error
 *
 * Output values remain unchanged on failure.
 */
static int load_sump_counters(const char *fileName,
                              uint64_t *cycles,
                              uint64_t *runtime)
{
    FILE *fp;
    char data[256];
    char *line;
    char *next;
    size_t length;
    uint64_t newCycles = 0;
    uint64_t newRuntime = 0;
    int haveCycles = 0;
    int haveRuntime = 0;
    int readError;

    fp = fopen(fileName, "r");

    if (!fp)
        return errno == ENOENT ? 1 : -1;

    length = fread(data, 1, sizeof(data), fp);

    readError = ferror(fp);

    if (fclose(fp) != 0)
        readError = 1;

    if (readError || length == 0 ||
        length >= sizeof(data) ||
        memchr(data, '\0', length) != NULL)
        return -1;

    data[length] = '\0';
    line = data;

    while (1) {
        next = strchr(line, '\n');

        if (next)
            *next++ = '\0';

        if (!haveCycles &&
            parse_counter_line(line, SUMP_CYCLE_FIELD,
                               &newCycles) == 0) {
            haveCycles = 1;
        }
        else if (!haveRuntime &&
                 parse_counter_line(line, SUMP_TIME_FIELD,
                                    &newRuntime) == 0) {
            haveRuntime = 1;
        }
        else {
            return -1;
        }

        if (!next || !*next)
            break;

        line = next;
    }

    if (!haveCycles || !haveRuntime)
        return -1;

    *cycles = newCycles;
    *runtime = newRuntime;

    return 0;
}

/*
 * Persist a complete counter record.
 *
 * Synchronize the temporary file before rename,
 * then synchronize the containing directory.
 */
static int store_sump_counters(const char *directory,
                               uint64_t cycles,
                               uint64_t runtime)
{
    char fileName[128];
    char temporary[256];
    char record[128];
    int length;
    int fd;
    int dirfd;
    int result = -1;
    int rc;

    if (join_path(fileName, sizeof(fileName),
                  directory, SUMP_CYCLE_STAT_FILE) < 0)
        return -1;

    length = snprintf(record, sizeof(record),
                      "%s:\t%" PRIu64 "\n%s:\t%" PRIu64 "\n",
                      SUMP_CYCLE_FIELD, cycles,
                      SUMP_TIME_FIELD, runtime);

    if (length < 0 || (size_t)length >= sizeof(record))
        return -1;

    rc = snprintf(temporary, sizeof(temporary),
                  "%s.tmp.XXXXXX", fileName);

    if (rc < 0 || (size_t)rc >= sizeof(temporary))
        return -1;

    dirfd = open(directory, O_RDONLY | O_DIRECTORY);

    if (dirfd < 0)
        return -1;

    fd = mkstemp(temporary);

    if (fd < 0) {
        close(dirfd);
        return -1;
    }

    if (fchmod(fd, 0644) == 0 &&
        write_all(fd, record, (size_t)length) == 0 &&
        fsync(fd) == 0)
        result = 0;

    if (close(fd) < 0)
        result = -1;

    if (result == 0) {
        if (rename(temporary, fileName) < 0) {
            result = -1;
        }
        else if (fsync(dirfd) < 0) {
            fprintf(stderr,
                    "Counter file replaced, but directory "
                    "synchronization failed\n");
            result = -1;
        }
    }

    if (result < 0)
        unlink(temporary);

    if (close(dirfd) < 0)
        result = -1;

    return result;
}

void setupSumpData(void)
{
    char fileName[128];
    int rc;

    sumpStatsWritable = 0;

    if (join_path(fileName, sizeof(fileName),
                  logFolder, SUMP_CYCLE_STAT_FILE) < 0) {
        fprintf(stderr, "Invalid sump counter path\n");
        return;
    }

    rc = load_sump_counters(fileName,
                            &sumpRunCycles,
                            &sumpRunTime_ms);

    if (rc == 1) {
        fprintf(stderr,
                "WARNING: Counter file missing: %s. "
                "Persistent updates disabled until restored "
                "or explicitly initialized.\n", fileName);
    }
    else if (rc < 0) {
        fprintf(stderr,
                "ERROR: Cannot load sump counters: %s. "
                "Persistent updates disabled.\n", fileName);
    }
    else {
        sumpStatsWritable = 1;
    }

    printf("Initial Sump Cycle Count: %" PRIu64 ", "
           "Initial Sump Run Time: %" PRIu64 "ms\n",
           sumpRunCycles, sumpRunTime_ms);
}

void UpdateSumpStats(void)
{
    if (!sumpStatsWritable) {
        fprintf(stderr,
                "WARNING: Persistent sump counter update skipped\n");
        return;
    }

    if (store_sump_counters(logFolder,
                            sumpRunCycles,
                            sumpRunTime_ms) < 0) {
        fprintf(stderr,
                "ERROR: Failed to persist sump counters\n");
    }
}

int setupLogDir(char *logDir)
{
    struct stat st;

    if (logDir == NULL || *logDir == '\0') {
        errno = EINVAL;
        return -1;
    }

    if (stat(logDir, &st) < 0) {
        if (errno != ENOENT)
            return -1;

        if (mkdir(logDir, 0777) < 0 && errno != EEXIST)
            return -1;

        if (stat(logDir, &st) < 0)
            return -1;
    }

    if (!S_ISDIR(st.st_mode)) {
        errno = ENOTDIR;
        return -1;
    }

    return faccessat(AT_FDCWD, logDir,
                     W_OK | X_OK, AT_EACCESS);
}
int setupAlarmThreshold(char sensorid,
                        unsigned int th_low,
                        unsigned int th_high)
{
    char buf[4];

    if (th_low > UINT16_MAX ||
        th_high > UINT16_MAX ||
        th_low > th_high) {
        fprintf(stderr, "Invalid sensor alarm thresholds\n");
        return -1;
    }

    buf[0] = (char)(th_low >> 8);
    buf[1] = (char)(th_low & 0xFF);
    buf[2] = (char)(th_high >> 8);
    buf[3] = (char)(th_high & 0xFF);

    return SendCmd(SENSOR, SET_ALARM_THRESHOLD,
                   sensorid, buf, sizeof(buf));
}

int setupAlarmThresholds(void)
{
#define CURRENT_LOW_TH_ma  100
#define CURRENT_HIGH_TH_ma 1000
#define DIST_LOW_TH_inches 0
#define DIST_HIGH_TH_inches 24.58

    /*
     * Distance alarm configuration remains disabled.
     * Preserve the existing Arduino configuration.
     */

    return setupAlarmThreshold(CURRENTPROBE,
                               CURRENT_LOW_TH_ma,
                               CURRENT_HIGH_TH_ma);
}

int arduinoReset(int fd)
{
    char flushBuf[32] = {0};

    if (fd < 0) {
        errno = EBADF;
        return -1;
    }

    int written = i2cWriteBlock(
        flushBuf, sizeof(flushBuf), fd);

    if (written != (int)sizeof(flushBuf)) {
        fprintf(stderr,
                "Arduino reset write failed: %d of %zu bytes\n",
                written, sizeof(flushBuf));
        return -1;
    }

    sleep(1);
    return 0;
}

struct app_options {
    char *log_directory;
    char *email_to;
    char *email_from;
    int verbose;
};

enum parse_result {
    PARSE_ERROR = -1,
    PARSE_OK = 0,
    PARSE_HELP = 1
};

void PrintSyntax(const char *executableName)
{
    printf("\n%s Version %.2f\n", executableName, VERSION);
    printf("Usage: %s -l DIRECTORY [options]\n", executableName);
    printf("\nOptions:\n");
    printf("  -l DIRECTORY  Local data directory (required)\n");
    printf("  -t ADDRESS    Email notification recipient\n");
    printf("  -f ADDRESS    Email notification sender\n");
    printf("  -v            Enable verbose output (default)\n");
    printf("  -q            Disable verbose output\n");
    printf("  -h, --help, -?, /?  Display help\n");
    printf("\nEmail addresses must be supplied together.\n");
}

static int parse_arguments(int argc, char *argv[],
                           struct app_options *options)
{
    struct app_options parsed = {
        .verbose = 1
    };

    for (int i = 1; i < argc; i++) {
        const char *argument = argv[i];
        char **destination = NULL;

        if (strcmp(argument, "-h") == 0 ||
            strcmp(argument, "--help") == 0 ||
            strcmp(argument, "-?") == 0 ||
            strcmp(argument, "/?") == 0)
            return PARSE_HELP;

        if (strcmp(argument, "-v") == 0) {
            parsed.verbose = 1;
            continue;
        }

        if (strcmp(argument, "-q") == 0) {
            parsed.verbose = 0;
            continue;
        }

        if (strcmp(argument, "-l") == 0)
            destination = &parsed.log_directory;
        else if (strcmp(argument, "-t") == 0)
            destination = &parsed.email_to;
        else if (strcmp(argument, "-f") == 0)
            destination = &parsed.email_from;
        else {
            fprintf(stderr, "Unknown option: %s\n", argument);
            return PARSE_ERROR;
        }

        if (*destination != NULL) {
            fprintf(stderr, "Duplicate option: %s\n", argument);
            return PARSE_ERROR;
        }

        if (i + 1 >= argc ||
            argv[i + 1][0] == '\0' ||
            argv[i + 1][0] == '-') {
            fprintf(stderr, "Missing value for %s\n", argument);
            return PARSE_ERROR;
        }

        *destination = argv[++i];
    }

    if (parsed.log_directory == NULL) {
        fprintf(stderr, "Log directory (-l) is required\n");
        return PARSE_ERROR;
    }

    if ((parsed.email_to == NULL) !=
        (parsed.email_from == NULL)) {
        fprintf(stderr,
                "Both email addresses must be supplied together\n");
        return PARSE_ERROR;
    }

    if ((parsed.email_to &&
         strpbrk(parsed.email_to, "\r\n")) ||
        (parsed.email_from &&
         strpbrk(parsed.email_from, "\r\n"))) {
        fprintf(stderr, "Invalid email address characters\n");
        return PARSE_ERROR;
    }

    *options = parsed;
    return PARSE_OK;
}

int main(int argc, char *argv[])
{
    const int deviceI2CAddress = 0x04;
    struct app_options options;
    pthread_t arduinoIntThread;
    int rc;

    rc = parse_arguments(argc, argv, &options);

    if (rc == PARSE_HELP) {
        PrintSyntax(argv[0]);
        return EXIT_SUCCESS;
    }

    if (rc != PARSE_OK) {
        PrintSyntax(argv[0]);
        return EXIT_FAILURE;
    }

    logFolder = options.log_directory;
    emailAddressTo = options.email_to;
    emailAddressFrom = options.email_from;
    verbose = options.verbose;

    printf("Using %s for log directory\n", logFolder);

    if (setupLogDir(logFolder) < 0) {
        fprintf(stderr, "Invalid log directory %s: %s\n",
                logFolder, strerror(errno));
        return EXIT_FAILURE;
    }

    setupSumpData();

    if (wiringPiSetup() < 0) {
        fprintf(stderr, "Unable to setup wiringPi: %s\n",
                strerror(errno));
        return EXIT_FAILURE;
    }

    arduinoI2Cfd = wiringPiI2CSetup(deviceI2CAddress);

    if (arduinoI2Cfd < 0) {
        fprintf(stderr, "Unable to setup Arduino I2C: %s\n",
                strerror(errno));
        return EXIT_FAILURE;
    }

    pinMode(ARDUINO_I2C_READY, INPUT);

    if (arduinoReset(arduinoI2Cfd) < 0) {
        fprintf(stderr, "Unable to reset Arduino communications\n");
        close(arduinoI2Cfd);
        return EXIT_FAILURE;
    }

    initRequestList(&reqList, handle_event);

    rc = pthread_create(&arduinoIntThread, NULL,
                        handle_requests_loop, &reqList);

    if (rc != 0) {
        fprintf(stderr, "Unable to create request worker: %s\n",
                strerror(rc));
        return EXIT_FAILURE;
    }

    if (wiringPiISR(ARDUINO_INT_PIO, INT_EDGE_RISING,
                    &arduinoInterrupt) < 0) {
        fprintf(stderr, "Unable to setup ISR: %s\n",
                strerror(errno));
        return EXIT_FAILURE;
    }

    /* Preserve the original initial request ordering. */
    add_request(&reqList, GET_EVENT);
    add_request(&reqList, INIT);

    create_timer(DISTANCE_INTERVAL, distance_thread);

    /* Current polling intentionally disabled. */
    /* create_timer(CURRENT_INTERVAL, current_thread); */

    create_timer(TEMP_HUMIDITY_SCHEDULER_INTERVAL,
                 temp_humidity_thread);

    if (emailAddressTo != NULL) {
        sendmail(emailAddressTo, emailAddressFrom,
                 "sump monitor info: started",
                 "monitoring started");
    }

    printf("Sump monitoring initialized\n");

    rc = pthread_join(arduinoIntThread, NULL);

    if (rc != 0)
        fprintf(stderr, "Request worker join failed: %s\n",
                strerror(rc));
    else
        fprintf(stderr, "Request worker terminated unexpectedly\n");

    return EXIT_FAILURE;
}
