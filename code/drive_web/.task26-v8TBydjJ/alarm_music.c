#include <signal.h>
#include <stddef.h>
#include <stdio.h>
#include <wiringPi.h>
#include <softTone.h>

#define BUZZER_PIN 0  /* WiringPi 0, BCM GPIO17, physical pin 11 */
#define BPM 96
#define NOTE_GAP_MS 20U
#define SECTION(notes) { notes, sizeof(notes) / sizeof((notes)[0]) }

/* Numbered notation in A (middle 1 = A4). Values are frequencies in Hz. */
enum Pitch {
    REST = 0,
    L3 = 277, L5 = 330, L6 = 370, L7 = 415,
    M1 = 440, M2 = 494, M3 = 554, M5 = 659, M6 = 740,
    H1 = 880, H2 = 988, H3 = 1109, H5 = 1319, H6 = 1480
};

struct Note {
    int pitch;
    unsigned int sixteenths;
};

struct Section {
    const struct Note *notes;
    size_t count;
};

/* One quarter note = 4 units. Each line is a bar unless marked as tied.
 * Score: https://www.cangqiang.com.cn/d/35746.html
 */
static const struct Note verse[] = {
    {L6, 8}, {M3, 8},
    {L6, 4}, {M1, 4}, {L6, 4}, {L5, 4},
    {L3, 16},
    {REST, 4}, {M3, 4}, {M2, 4}, {M1, 4},
    {L5, 8}, {M2, 8},
    {L5, 4}, {L7, 4}, {L6, 2}, {L5, 2}, {L5, 2}, {L6, 2},
    {L6, 16},
    {REST, 16},

    {L6, 8}, {M3, 8},
    {L6, 4}, {M1, 4}, {L6, 4}, {L5, 4},
    {L3, 16},
    {REST, 4}, {M3, 4}, {M2, 4}, {M1, 4},
    {L5, 8}, {M2, 8},
    {L5, 4}, {L7, 4}, {L6, 2}, {L5, 2}, {L5, 2}, {L6, 2},
    {L6, 16},
    {REST, 16},

    {M1, 2}, {M1, 2}, {M1, 2}, {L5, 2}, {M1, 4}, {M2, 2}, {M3, 2},
    {M2, 2}, {M2, 2}, {M2, 2}, {M1, 2}, {M2, 8},
    {M2, 2}, {M2, 2}, {M2, 2}, {M1, 2}, {M2, 4}, {M3, 4},
    {L6, 2}, {L6, 2}, {L6, 2}, {L5, 2}, {L6, 8},
    {M1, 2}, {M1, 2}, {M1, 2}, {L5, 2}, {M1, 4}, {M2, 2}, {M3, 2},
    {M2, 2}, {M2, 2}, {M2, 2}, {M1, 2}, {M2, 4}, {M3, 2}, {M5, 2},
    {M6, 2}, {M6, 2}, {M6, 2}, {M6, 2}, {M6, 4}, {M3, 2}, {M6, 2},
    {M5, 16}
};

static const struct Note chorus[] = {
    {M3, 4}, {M6, 4}, {M6, 2}, {H1, 2}, {M6, 2}, {M5, 2},
    {M3, 2}, {M3, 2}, {M3, 2}, {M2, 2}, {M3, 2}, {M5, 2}, {M2, 2}, {M1, 2},
    {M2, 4}, {M2, 2}, {M1, 2}, {M2, 4}, {M2, 2}, {M1, 2},
    {M2, 2}, {M3, 2}, {M3, 2}, {M2, 2}, {M3, 8},
    {M3, 4}, {M6, 4}, {M6, 2}, {H1, 2}, {M6, 2}, {M5, 2},
    {M3, 2}, {M3, 2}, {M3, 2}, {M2, 2}, {M3, 2}, {M5, 2}, {M2, 2}, {M1, 2},
    {M2, 4}, {M2, 2}, {M1, 2}, {M2, 4}, {M2, 2}, {M3, 2},
    {M2, 2}, {M1, 2}, {L6, 2}, {L5, 2}, {L6, 8},

    {M3, 4}, {M6, 4}, {M6, 2}, {H1, 2}, {M6, 2}, {M5, 2},
    {M3, 2}, {M3, 2}, {M3, 2}, {M2, 2}, {M3, 2}, {M5, 2}, {M2, 2}, {M1, 2},
    {M2, 4}, {M2, 2}, {M1, 2}, {M2, 4}, {M2, 2}, {M1, 2},
    {M2, 2}, {M3, 2}, {M3, 2}, {M5, 2}, {M3, 8},
    {M3, 4}, {M6, 4}, {M6, 2}, {H1, 2}, {M6, 2}, {M5, 2},
    {M3, 2}, {M3, 2}, {M3, 2}, {M2, 2}, {M3, 2}, {M5, 2}, {M2, 2}, {M1, 2},
    {M2, 4}, {M2, 2}, {M1, 2}, {M2, 4}, {M3, 4},
    {M2, 2}, {M2, 2}, {L6, 2}, {L5, 2}, {L6, 8}
};

static const struct Note first_interlude[] = {
    {L6, 16},
    {REST, 2}, {L5, 2}, {L6, 2}, {L5, 2}, {L3, 2}, {L5, 2}, {L6, 2}, {L5, 2},
    {L6, 32},  /* Two tied bars. */
    {L6, 16},
    {REST, 2}, {L5, 2}, {L6, 2}, {L5, 2}, {L3, 2}, {L5, 2}, {L6, 2}, {L5, 2},
    {L6, 32}
};

static const struct Note second_interlude[] = {
    {M3, 3}, {M3, 1}, {M3, 2}, {M2, 2}, {M6, 3}, {M6, 1},
    {M6, 10},  /* Tie across the bar line. */
    {H3, 2}, {H3, 2}, {H1, 2}, {H1, 4},
    {H1, 6}, {H2, 2}, {H1, 4}, {M3, 4},
    {M3, 16},
    {REST, 4}, {H3, 4}, {H3, 6}, {H6, 2},
    {H6, 6}, {H3, 2}, {H3, 8},
    {H1, 4}, {H2, 2}, {H1, 2}, {H5, 4}, {H3, 2},
    {H3, 18}  /* Tie into the next bar. */
};

static const struct Note ending[] = {
    {L5, 4}, {L6, 2}, {L6, 2}, {M3, 4}, {M1, 4},
    {L6, 8}, {M3, 4}, {M5, 4},
    {L6, 2}, {M1, 2}, {L6, 2}, {L5, 2}, {L3, 4}, {M2, 2}, {M1, 2},
    {M1, 4}, {L6, 16}  /* Last note is tied into the final beat. */
};

static const struct Section song[] = {
    SECTION(verse),
    SECTION(chorus),
    SECTION(first_interlude),
    SECTION(verse),
    SECTION(chorus),
    SECTION(second_interlude),
    SECTION(chorus),
    SECTION(ending)
};

static volatile sig_atomic_t stop_requested;

static void stop_playback(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

/* A stop from the remote must also interrupt long notes and rests. */
static void wait_ms(unsigned int remaining)
{
    while (remaining && !stop_requested) {
        unsigned int slice = remaining > 10U ? 10U : remaining;
        delay(slice);
        remaining -= slice;
    }
}

static void play_section(const struct Section *section)
{
    for (size_t i = 0; i < section->count && !stop_requested; ++i) {
        const struct Note note = section->notes[i];
        const unsigned int duration_ms =
            (60000U * note.sixteenths + BPM * 2U) / (BPM * 4U);

        softToneWrite(BUZZER_PIN, note.pitch);
        if (note.pitch == REST || duration_ms <= NOTE_GAP_MS) {
            wait_ms(duration_ms);
        } else {
            wait_ms(duration_ms - NOTE_GAP_MS);
            softToneWrite(BUZZER_PIN, REST);
            wait_ms(NOTE_GAP_MS);
        }
    }
}

int main(void)
{
    signal(SIGINT, stop_playback);
    signal(SIGTERM, stop_playback);
    if (wiringPiSetup() == -1 || softToneCreate(BUZZER_PIN) == -1) {
        fputs("Could not initialize the WiringPi buzzer.\n", stderr);
        return 1;
    }

    puts("ready");
    fflush(stdout);

    while (!stop_requested) {
        for (size_t i = 0; i < sizeof(song) / sizeof(song[0]) && !stop_requested; ++i) {
            play_section(&song[i]);
        }

        if (!stop_requested) {
            wait_ms(1000);
        }
    }

    softToneWrite(BUZZER_PIN, REST);
    softToneStop(BUZZER_PIN);
    digitalWrite(BUZZER_PIN, LOW);
    return 0;
}

