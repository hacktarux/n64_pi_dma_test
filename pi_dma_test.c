#include <libdragon.h>
#include <memory.h>
#include <stdbool.h>

/* 1 = generate logfiles on SD; 0 = run the test */
#define MODE_GENERATE     0

/* Which tests to run */
#define ENABLE_TEST_CART_TO_RAM   1   /* PI_WR_LEN: ROM (dom1) -> RDRAM */
#define ENABLE_TEST_RAM_TO_SRAM   1   /* PI_RD_LEN: RDRAM -> SRAM (dom2) */

/* 1 = run only a short diagnostic on the failing case (RAM=0x7f6, size 3)
   and stop; 0 = run the normal tests. */
#define DIAG_SRAM                 0

/* Enable timing tests. This will test if the emulator is accurately
   emulating the PI DMA behavior with respect to timing. */
#define ENABLE_TIMING_TESTS   1

/* Allow for some slack in timing tests, to account for
   differences in emulators and hardware. This is set at 10% for now. */
#define TIMING_TEST_TOLERANCE 	0.1f

#define BUFFER_SIZE       512
#define MAX_DMA_SIZE      384          /* sizes tested: 1 .. MAX_DMA_SIZE-1 */

/* SRAM (PI domain 2). A standard N64 SRAM chip is 256 Kbit = 32 KiB.
   We never access anything beyond SRAM_SIZE. */
#define SRAM_PHYS_BASE    0x08000000u
#define SRAM_SIZE         0x8000u
#define SRAM_CPU          ((volatile uint32_t*)0xA8000000)   /* KSEG1 (uncached) */

/* Offsets (in bytes) inside SRAM used as DMA destination. Every entry adds
   64 logfiles of ~400 KiB. Must be even. The test window is BUFFER_SIZE bytes
   starting at the SRAM base, so each offset must satisfy:
       offset + MAX_DMA_SIZE + SRAM_SLACK <= BUFFER_SIZE   (=> offset <= 112) */
#define SRAM_SLACK        16
static const int sram_offsets[] = { 0 };
#define NUM_SRAM_OFFSETS  ((int)(sizeof(sram_offsets)/sizeof(sram_offsets[0])))

/* Source pattern buffer is a bit larger than BUFFER_SIZE so that any DMA
   rounding/overrun reads deterministic data. */
#define SRC_FILL_SIZE     (BUFFER_SIZE + 64)

_Static_assert(BUFFER_SIZE <= SRAM_SIZE, "test window exceeds SRAM size");

uint8_t *ram_buffer  = (uint8_t*)0x80300780;   /* DMA dest (ROM->RAM) / DMA source (RAM->SRAM) */
uint8_t *ram_buffer2 = (uint8_t*)0x80310000;   /* snapshot after first transfer */
uint8_t *ram_buffer3 = (uint8_t*)0x80311000;   /* snapshot after follow-up transfer (SRAM test) */
uint8_t *prime_buffer = (uint8_t*)0x80312000;  /* 8-byte aligned, used to prime the PI internal buffer */

/* The PI uses an internal 128-byte buffer for DMA. For odd-length or
   misaligned transfers, some bytes written to the device are NOT taken from
   RDRAM but are whatever the buffer contained from the previous PI DMA
   (including DMAs done by the SD/ROM drivers between iterations). To make the
   results reproducible we prime the buffer with a known pattern before each
   measured DMA. The prime DMA targets an SRAM area outside the test window. */
#define PRIME_SIZE          128
#define PRIME_BYTE          0xCC     /* must not appear in the source pattern nor be 0xAA */
#define SRAM_PRIME_OFFSET   0x1000   /* only used when PRIME_FROM_ROM == 0 */

/* 1 = prime the PI internal buffer with a ROM->RAM DMA of PRIME_SIZE bytes
       read from "prime.dat" (DFS file made only of PRIME_BYTE, >= 128 bytes).
       This does not depend on the RDRAM->PI path under test.
   0 = prime with an aligned RDRAM->SRAM DMA (no extra file needed). */
#define PRIME_FROM_ROM      1

static uint32_t prime_rom_addr = 0;
uint8_t *log_buffer  = (uint8_t*)0x80320000;

volatile uint32_t * const PI_regs = (volatile uint32_t*)0xa4600000;

#define PI_DRAM_ADDR_REG       PI_regs[0]
#define PI_CART_ADDR_REG       PI_regs[1]
#define PI_RD_LEN_REG          PI_regs[2]   /* RDRAM -> cart (a.k.a. "write to cart") */
#define PI_WR_LEN_REG          PI_regs[3]   /* cart -> RDRAM (a.k.a. "read from cart") */
#define PI_STATUS_REG          PI_regs[4]
#define PI_BSD_DOM1_LAT_REG    PI_regs[5]
#define PI_BSD_DOM1_PWD_REG    PI_regs[6]
#define PI_BSD_DOM1_PGS_REG    PI_regs[7]
#define PI_BSD_DOM1_RLS_REG    PI_regs[8]
#define PI_BSD_DOM2_LAT_REG    PI_regs[9]
#define PI_BSD_DOM2_PWD_REG    PI_regs[10]
#define PI_BSD_DOM2_PGS_REG    PI_regs[11]
#define PI_BSD_DOM2_RLS_REG    PI_regs[12]

static int nfails = 0;
static int nfailstimings = 0;
static bool check_timings = ENABLE_TIMING_TESTS;

/* A copy of DMA read from libdragon, that also times the transfer.
   (cart -> RDRAM, domain 1 / ROM) */
uint32_t my_dma_read(void * ram_address, unsigned long pi_address, unsigned long len) 
{
    assert(len > 0);

    disable_interrupts();

    dma_wait();
    MEMORY_BARRIER();
    PI_regs[0] = (uint32_t)ram_address;
    MEMORY_BARRIER();
    PI_regs[1] = (pi_address | 0x10000000) & 0x1FFFFFFF;
    MEMORY_BARRIER();
    PI_regs[3] = len-1;
    MEMORY_BARRIER();

    volatile uint32_t t0 = TICKS_READ();
    MEMORY_BARRIER();
    dma_wait();
    MEMORY_BARRIER();
    volatile uint32_t t1 = TICKS_READ();
    MEMORY_BARRIER();

    // Clear PI interrupt. This is strictly not necessary but might simplify
    // testing in some emulators.
    PI_STATUS_REG = 0x2;

    enable_interrupts();

    return TICKS_DISTANCE(t0, t1);
}

void my_dma_read_len_only(unsigned long len) {
    assert(len > 0);

    disable_interrupts();
    dma_wait();
    MEMORY_BARRIER();
    PI_regs[3] = len-1;
    MEMORY_BARRIER();
    dma_wait();

    // Clear PI interrupt. This is strictly not necessary but might simplify
    // testing in some emulators.
    PI_STATUS_REG = 0x2;

    enable_interrupts();
}

/* DMA write (RDRAM -> cart device), that also times the transfer.
   Note: pi_address is the FULL physical PI address (e.g. 0x08000000 for SRAM),
   no 0x10000000 is ORed in here (unlike my_dma_read). */
uint32_t my_dma_write(const void * ram_address, unsigned long pi_address, unsigned long len)
{
    assert(len > 0);

    disable_interrupts();

    dma_wait();
    MEMORY_BARRIER();
    PI_DRAM_ADDR_REG = PhysicalAddr((void*)ram_address);
    MEMORY_BARRIER();
    PI_CART_ADDR_REG = pi_address & 0x1FFFFFFF;
    MEMORY_BARRIER();
    PI_RD_LEN_REG = len-1;
    MEMORY_BARRIER();

    volatile uint32_t t0 = TICKS_READ();
    MEMORY_BARRIER();
    dma_wait();
    MEMORY_BARRIER();
    volatile uint32_t t1 = TICKS_READ();
    MEMORY_BARRIER();

    PI_STATUS_REG = 0x2;

    enable_interrupts();

    return TICKS_DISTANCE(t0, t1);
}

/* Second DMA write, only touching the length register (so DRAM/CART address
   registers keep the values left by the previous transfer). */
void my_dma_write_len_only(unsigned long len) {
    assert(len > 0);

    disable_interrupts();
    dma_wait();
    MEMORY_BARRIER();
    PI_RD_LEN_REG = len-1;
    MEMORY_BARRIER();
    dma_wait();

    PI_STATUS_REG = 0x2;

    enable_interrupts();
}

/* Fill the PI internal DMA buffer with a known pattern by doing an aligned
   128-byte RDRAM -> SRAM DMA (to an area outside the test window). */
static void pi_prime_internal_buffer(void) {
#if PRIME_FROM_ROM
    // ROM -> RDRAM, 128 bytes, 8-byte aligned destination: well-defined DMA
    // that fills the whole internal buffer with PRIME_BYTE.
    my_dma_read(prime_buffer, prime_rom_addr, PRIME_SIZE);
#else
    static bool initialized = false;
    if (!initialized) {
        memset(prime_buffer, PRIME_BYTE, PRIME_SIZE);
        data_cache_hit_writeback_invalidate(prime_buffer, PRIME_SIZE);
        initialized = true;
    }
    my_dma_write(prime_buffer, SRAM_PHYS_BASE + SRAM_PRIME_OFFSET, PRIME_SIZE);
#endif
}

/* CPU access to SRAM. We deliberately avoid DMA to inspect SRAM contents, so
   that the write-DMA test does not depend on the read-DMA behavior.
   PI bus accesses from the CPU are 32-bit; SRAM is big-endian as seen by CPU. */
/* IMPORTANT: CPU writes to the PI bus are asynchronous. The PI latches the
   value, releases the CPU immediately, and performs the two 16-bit bus writes
   in background, with PI_STATUS "IO busy" set. While IO busy is set:
     - further writes are silently DROPPED
     - reads (from any PI address) return the value being written, not the
       real content of the device.
   So we must wait for the PI to become idle after EVERY write, and before
   every read that follows a write. dma_wait() polls PI_STATUS (DMA|IO busy). */
static void sram_write32(int word_idx, uint32_t value) {
    dma_wait();
    MEMORY_BARRIER();
    SRAM_CPU[word_idx] = value;
    MEMORY_BARRIER();
    dma_wait();
}

static uint32_t sram_read32(int word_idx) {
    dma_wait();
    MEMORY_BARRIER();
    uint32_t v = SRAM_CPU[word_idx];
    MEMORY_BARRIER();
    return v;
}

static void sram_fill(uint8_t v, int size) {
    uint32_t w = (uint32_t)v * 0x01010101u;
    for (int i = 0; i < size/4; i++)
        sram_write32(i, w);
}

static void sram_dump(uint8_t *dst, int size) {
    for (int i = 0; i < size/4; i++) {
        uint32_t w = sram_read32(i);
        dst[i*4+0] = w >> 24;
        dst[i*4+1] = w >> 16;
        dst[i*4+2] = w >> 8;
        dst[i*4+3] = w;
    }
}

/* Fill a buffer with a deterministic pattern that never contains 0xAA
   (the value we prefill SRAM with), so any byte written is detectable. */
static void fill_src_pattern(uint8_t *buf, int size) {
    for (int i = 0; i < size; i++) {
        uint8_t b = (uint8_t)((i * 31 + 7) ^ 0x5C);
        if (b == 0xAA) b = 0x55;            // SRAM prefill value
        if (b == PRIME_BYTE) b = 0x33;      // internal-buffer priming value
        buf[i] = b;
    }
}

#if !MODE_GENERATE

bool compare_buffer(uint8_t *ram_buffer, FILE *log, int sz, const char *errmsg) {
	int read = fread(log_buffer, 1, BUFFER_SIZE, log);
	assertf(read == BUFFER_SIZE, "invalid log file size");
	for (int i=0;i<BUFFER_SIZE;i++) {
		if (log_buffer[i] != ram_buffer[i]) {
			printf("ERROR with DMA size %d: %s.\n", sz, errmsg);

			int base = (i/16)*16;
			printf("Found:  %04x  ", base);
			for (int j=0;j<16;j++) printf("%02x ", ram_buffer[base+j]);
			printf("\n");
			printf("Expect: %04x  ", base);
			for (int j=0;j<16;j++) printf("%02x ", log_buffer[base+j]);
			printf("\n");
			printf("              ");
			for (int j=0;j<16;j++) printf("%s ", log_buffer[base+j] == ram_buffer[base+j] ? "  " : "^^");
			printf("\n");
			return false;
		}
	}
	return true;
}

/* Read timing + post-transfer registers from the log and compare them. */
static void check_timing_and_regs(FILE *log, int sz, uint32_t avgticks,
	uint32_t post_dst, uint32_t post_src, uint32_t post_len, const char *len_reg_name)
{
	uint16_t exp_minticks, exp_maxticks;
	uint32_t exp_post_src, exp_post_dst, exp_post_len;
	fread(&exp_minticks, 1, 2, log);
	fread(&exp_maxticks, 1, 2, log);
	fread(&exp_post_dst, 1, 4, log);
	fread(&exp_post_src, 1, 4, log);
	fread(&exp_post_len, 1, 4, log);

	if (check_timings) {
		if (avgticks < exp_minticks*(1.0f-TIMING_TEST_TOLERANCE) || avgticks > exp_maxticks*(1.0f+TIMING_TEST_TOLERANCE)) {
			printf("ERROR on timing of DMA of size %d.\n", sz);
			printf("Found:  %d\n", (int)avgticks);
			printf("Expect: [%d .. %d]\n", exp_minticks, exp_maxticks);
			printf("\n");
			nfails++;
			if (++nfailstimings == 8) {
				printf("FATAL: Too many timing errors, disabling checks\n");
				check_timings = false;
			}
		}
	}

	if (exp_post_dst != post_dst) {
		printf("ERROR on PI_DRAM_ADDR_REG after DMA of size %d.\n", sz);
		printf("Found:  %08lx\n", (unsigned long)post_dst);
		printf("Expect: %08lx\n", (unsigned long)exp_post_dst);
		printf("\n");
		nfails++;
	}
	if (exp_post_src != post_src) {
		printf("ERROR on PI_CART_ADDR_REG after DMA of size %d.\n", sz);
		printf("Found:  %08lx\n", (unsigned long)post_src);
		printf("Expect: %08lx\n", (unsigned long)exp_post_src);
		printf("\n");
		nfails++;
	}
	if (exp_post_len != post_len) {
		printf("ERROR on %s after DMA of size %d.\n", len_reg_name, sz);
		printf("Found:  %08lx\n", (unsigned long)post_len);
		printf("Expect: %08lx\n", (unsigned long)exp_post_len);
		printf("\n");
		nfails++;
	}
}

#endif /* !MODE_GENERATE */

/* ------------------------------------------------------------------------
   Test 1: cart (ROM, domain 1) -> RDRAM   [original test]
   ------------------------------------------------------------------------ */
#if ENABLE_TEST_CART_TO_RAM
static void test_cart_to_ram(uint32_t rom_buffer)
{
	for (int ram_offs = 0x0; ram_offs < 0x80; ram_offs+=2) {
		for (int rom_offs = 0; rom_offs < 2; rom_offs+=2) {

			FILE *log; char logfn[256];

			#if MODE_GENERATE
			sprintf(logfn, "sd:/pidma_ram%x_rom%d.log", ram_offs+0x780, rom_offs);
			log = fopen(logfn, "wb");
			assertf(log, "Cannot create logfile: %s", logfn);
			#else
			sprintf(logfn, "rom:/pidma_ram%x_rom%d.log", ram_offs+0x780, rom_offs);
			log = asset_fopen(logfn, NULL);
			assertf(log, "Cannot open logfile: %s", logfn);
			#endif

			printf("[ROM->RAM] Offsets: RAM=0x%x, ROM=0x%x...\n", ram_offs+0x780, rom_offs);

			for (int sz = 1; sz < MAX_DMA_SIZE; sz++) {
				memset(ram_buffer, 0xAA, BUFFER_SIZE);
				data_cache_hit_writeback_invalidate(ram_buffer, BUFFER_SIZE);

				// Do 8 runs to find min/max range
				int nruns = MODE_GENERATE ? 8 : (check_timings ? 4 : 1);
				uint16_t minticks = 65535, maxticks = 0;
				uint32_t sumticks = 0;
				for (int r=0;r<nruns;r++) {
					uint16_t ticks = my_dma_read(ram_buffer+ram_offs, rom_buffer+rom_offs, sz);
					if (ticks < minticks) minticks = ticks;
					if (ticks > maxticks) maxticks = ticks;
					sumticks += ticks;
				}
				uint32_t avgticks = sumticks / nruns;

				uint32_t post_dst = PI_regs[0] - PhysicalAddr(ram_buffer);
				uint32_t post_src = PI_regs[1] - PhysicalAddr((void*)rom_buffer);
				uint32_t post_len = PI_regs[3];

				// Save the buffer
				memcpy(ram_buffer2, ram_buffer, BUFFER_SIZE);

				// Do a second DMA transfer of 8 bytes without touching the
				// src/dst registers.
				data_cache_hit_writeback_invalidate(ram_buffer, BUFFER_SIZE);
				my_dma_read_len_only(8);

				#if MODE_GENERATE
					(void)avgticks;
					fwrite(ram_buffer2, 1, BUFFER_SIZE, log);
					fwrite(&minticks, 1, 2, log);
					fwrite(&maxticks, 1, 2, log);
					fwrite(&post_dst, 1, 4, log);
					fwrite(&post_src, 1, 4, log);
					fwrite(&post_len, 1, 4, log);
					fwrite(ram_buffer, 1, BUFFER_SIZE, log);
				#else
					if (!compare_buffer(ram_buffer2, log, sz, "first transfer")) {
						nfails++;
						printf("Skipping rest of this test\n\n");
						break;
					}

					check_timing_and_regs(log, sz, avgticks, post_dst, post_src, post_len, "PI_WR_LEN_REG");

					if (!compare_buffer(ram_buffer, log, sz, "followup transfer of 8 bytes")) {
						nfails++;
						printf("Skipping rest of this test\n\n");
						break;
					}
				#endif
			}

			if (log) fclose(log);
		}
	}
}
#endif

/* ------------------------------------------------------------------------
   Test 2: RDRAM -> SRAM (domain 2, physical 0x08000000)

   For each (ram_offs, sram_offs, sz):
     1. prefill the first BUFFER_SIZE bytes of SRAM with 0xAA (CPU writes)
     2. DMA sz bytes from ram_buffer+ram_offs to SRAM+sram_offs
     3. snapshot the first BUFFER_SIZE bytes of SRAM (CPU reads)
     4. DMA 8 more bytes touching only PI_RD_LEN_REG, snapshot again
   The log layout is identical to the ROM->RAM test.
   ------------------------------------------------------------------------ */
#if ENABLE_TEST_RAM_TO_SRAM
static void test_ram_to_sram(void)
{
	for (int ram_offs = 0x0; ram_offs < 0x80; ram_offs+=2) {
		for (int si = 0; si < NUM_SRAM_OFFSETS; si++) {
			int sram_offs = sram_offsets[si];
			assertf((sram_offs & 1) == 0, "SRAM offset must be even");
			assertf(sram_offs + (MAX_DMA_SIZE-1) + SRAM_SLACK <= BUFFER_SIZE,
				"SRAM offset 0x%x too large for test window", sram_offs);

			FILE *log; char logfn[256];

			#if MODE_GENERATE
			sprintf(logfn, "sd:/pidma_wr_ram%x_sram%d.log", ram_offs+0x780, sram_offs);
			log = fopen(logfn, "wb");
			assertf(log, "Cannot create logfile: %s", logfn);
			#else
			sprintf(logfn, "rom:/pidma_wr_ram%x_sram%d.log", ram_offs+0x780, sram_offs);
			log = asset_fopen(logfn, NULL);
			assertf(log, "Cannot open logfile: %s", logfn);
			#endif

			printf("[RAM->SRAM] Offsets: RAM=0x%x, SRAM=0x%x...\n", ram_offs+0x780, sram_offs);

			for (int sz = 1; sz < MAX_DMA_SIZE; sz++) {
				// Prepare the source in RDRAM and make sure it is really in
				// RDRAM (writeback is what matters for RAM->PI; the invalidate
				// is just to be safe).
				fill_src_pattern(ram_buffer, SRC_FILL_SIZE);
				data_cache_hit_writeback_invalidate(ram_buffer, SRC_FILL_SIZE);

				// Known content in SRAM
				sram_fill(0xAA, BUFFER_SIZE);

				// Make the PI internal buffer content deterministic (see
				// pi_prime_internal_buffer). Must be the last PI DMA before
				// the measured one.
				pi_prime_internal_buffer();

				int nruns = MODE_GENERATE ? 8 : (check_timings ? 4 : 1);
				uint16_t minticks = 65535, maxticks = 0;
				uint32_t sumticks = 0;
				for (int r=0;r<nruns;r++) {
					// Every run must start from the same conditions, otherwise the
					// final SRAM content depends on the number of runs (8 when
					// generating, 4 when testing).
					int touched = (sram_offs + sz + SRAM_SLACK + 3) & ~3;
					if (touched > BUFFER_SIZE) touched = BUFFER_SIZE;
					if (r > 0) sram_fill(0xAA, touched);
					pi_prime_internal_buffer();
					uint16_t ticks = my_dma_write(ram_buffer+ram_offs, SRAM_PHYS_BASE+sram_offs, sz);
					if (ticks < minticks) minticks = ticks;
					if (ticks > maxticks) maxticks = ticks;
					sumticks += ticks;
				}
				uint32_t avgticks = sumticks / nruns;

				uint32_t post_dst = PI_DRAM_ADDR_REG - PhysicalAddr(ram_buffer);
				uint32_t post_src = PI_CART_ADDR_REG - SRAM_PHYS_BASE;
				uint32_t post_len = PI_RD_LEN_REG;

				// Snapshot SRAM after the first transfer
				sram_dump(ram_buffer2, BUFFER_SIZE);

				// Second DMA of 8 bytes without touching the addr registers.
				// Source (RDRAM) is unchanged, destination continues where the
				// previous transfer ended (hardware dependent: this is exactly
				// what we are testing).
				my_dma_write_len_only(8);
				sram_dump(ram_buffer3, BUFFER_SIZE);

				#if MODE_GENERATE
					(void)avgticks;
					fwrite(ram_buffer2, 1, BUFFER_SIZE, log);
					fwrite(&minticks, 1, 2, log);
					fwrite(&maxticks, 1, 2, log);
					fwrite(&post_dst, 1, 4, log);
					fwrite(&post_src, 1, 4, log);
					fwrite(&post_len, 1, 4, log);
					fwrite(ram_buffer3, 1, BUFFER_SIZE, log);
				#else
					if (!compare_buffer(ram_buffer2, log, sz, "SRAM content after first transfer")) {
						nfails++;
						printf("Skipping rest of this test\n\n");
						break;
					}

					check_timing_and_regs(log, sz, avgticks, post_dst, post_src, post_len, "PI_RD_LEN_REG");

					if (!compare_buffer(ram_buffer3, log, sz, "SRAM content after followup transfer of 8 bytes")) {
						nfails++;
						printf("Skipping rest of this test\n\n");
						break;
					}
				#endif
			}

			if (log) fclose(log);
		}
	}
}
#endif

#if DIAG_SRAM && ENABLE_TEST_RAM_TO_SRAM
/* Diagnostic: RDRAM source byte at offset i holds the value i, so every byte
   found in SRAM can be traced back to its RDRAM address (or recognized as
   coming from elsewhere: 0xCC = priming pattern, 0xAA = untouched). */
static void diag_show(const char *tag)
{
    uint32_t w0 = sram_read32(0), w1 = sram_read32(1);
    printf("  %-10s %08lx %08lx\n", tag, (unsigned long)w0, (unsigned long)w1);
}

static void diag_prefill(void)
{
    sram_write32(0, 0xAAAAAAAA);
    sram_write32(1, 0xAAAAAAAA);
}

static void diag_sram(uint32_t rom_buffer)
{
    for (int i = 0; i < SRC_FILL_SIZE; i++) ram_buffer[i] = (uint8_t)i;
    data_cache_hit_writeback_invalidate(ram_buffer, SRC_FILL_SIZE);

    printf("DIAG RAM=0x7f6 sz=3 (src byte i = i)\n");
    printf("SRAM bytes 0..7 after DMA:\n");

    printf("A) fill+prime+dma\n");
    for (int r = 0; r < 4; r++) {
        diag_prefill(); pi_prime_internal_buffer();
        my_dma_write(ram_buffer+0x76, SRAM_PHYS_BASE, 3);
        diag_show("run");
    }

    printf("B) fill+dma (no prime)\n");
    for (int r = 0; r < 4; r++) {
        diag_prefill();
        my_dma_write(ram_buffer+0x76, SRAM_PHYS_BASE, 3);
        diag_show("run");
    }

    printf("C) prime once, dma x4\n");
    diag_prefill(); pi_prime_internal_buffer();
    for (int r = 0; r < 4; r++) {
        my_dma_write(ram_buffer+0x76, SRAM_PHYS_BASE, 3);
        diag_show("run");
    }

    printf("D) after ROM->RAM dma\n");
    for (int r = 0; r < 3; r++) {
        diag_prefill();
        my_dma_read(ram_buffer2, rom_buffer, 128);
        my_dma_write(ram_buffer+0x76, SRAM_PHYS_BASE, 3);
        diag_show("run");
    }

    printf("E) aligned RAM, sz 3\n");
    diag_prefill(); pi_prime_internal_buffer();
    my_dma_write(ram_buffer+0x70, SRAM_PHYS_BASE, 3);
    diag_show("run");

    printf("F) RAM=0x7f6, sz 4\n");
    diag_prefill(); pi_prime_internal_buffer();
    my_dma_write(ram_buffer+0x76, SRAM_PHYS_BASE, 4);
    diag_show("run");

    printf("Diagnostic done\n");
    while (1) {}
}
#endif

int main(void) {
	console_init();
	console_set_debug(true);
	debug_init_usblog();
	debug_init_isviewer();

	if (dfs_init(DFS_DEFAULT_LOCATION) != DFS_ESUCCESS) {
		assertf(0, "Cannot initialize DFS");
	}

	uint32_t rom_buffer = dfs_rom_addr("counter.dat");
	assertf(rom_buffer != 0, "counter.dat not found in DFS");

	#if MODE_GENERATE
	printf("PI_DMA_TEST -- Generation mode\n\n");
	printf("This program requires a flashcart with a SD card.\n");
	printf("Make sure a SD is inserted or the program will crash.\n\n");
	printf("Generation will start in 1 second...\n");
	wait_ms(1000);

	if (!debug_init_sdfs("sd:/", 0)) {
		assertf(0, "Cannot initialize SDFS");
	}
	#else
	printf("PI_DMA_TEST -- Running test\n\n");
	#endif

	// Configure PI timing registers. These are the defaults that should have
	// been already set by the boot sequence, but we configure them explicitly
	// anyway just in case some funky menu of some SDK decided to tweak them.
	// Domain 1 (ROM)
	PI_BSD_DOM1_LAT_REG = 0x40;
	PI_BSD_DOM1_PWD_REG = 0x12;
	PI_BSD_DOM1_PGS_REG = 0x07;
	PI_BSD_DOM1_RLS_REG = 0x03;
	// Domain 2 (SRAM / FlashRAM) - usual values used by commercial games
	PI_BSD_DOM2_LAT_REG = 0x05;
	PI_BSD_DOM2_PWD_REG = 0x0C;
	PI_BSD_DOM2_PGS_REG = 0x0D;
	PI_BSD_DOM2_RLS_REG = 0x02;

	#if ENABLE_TEST_RAM_TO_SRAM
	// Sanity check: make sure an SRAM is actually mapped (cart save type must
	// be set to SRAM 256Kbit on flashcarts / emulators). WARNING: this test
	// overwrites the first bytes of the SRAM save.
	sram_write32(0, 0x12345678);
	sram_write32(1, 0x9ABCDEF0);
	uint32_t chk0 = sram_read32(0);
	uint32_t chk1 = sram_read32(1);
	assertf(chk0 == 0x12345678 && chk1 == 0x9ABCDEF0,
		"SRAM not responding (read %08lx %08lx): set save type to SRAM 256Kbit (32KiB)",
		(unsigned long)chk0, (unsigned long)chk1);

	#if PRIME_FROM_ROM
	prime_rom_addr = dfs_rom_addr("prime.dat");
	assertf(prime_rom_addr != 0, "prime.dat not found in DFS (>=128 bytes of 0x%02x)", PRIME_BYTE);
	my_dma_read(prime_buffer, prime_rom_addr, PRIME_SIZE);
	data_cache_hit_writeback_invalidate(prime_buffer, PRIME_SIZE);
	for (int i = 0; i < PRIME_SIZE; i++)
		assertf(prime_buffer[i] == PRIME_BYTE,
			"prime.dat must only contain 0x%02x (byte %d is 0x%02x)",
			PRIME_BYTE, i, prime_buffer[i]);
	#endif

	#if DIAG_SRAM
	diag_sram(rom_buffer);
	#endif
	#endif

	#if ENABLE_TEST_CART_TO_RAM
	test_cart_to_ram(rom_buffer);
	#endif

	#if ENABLE_TEST_RAM_TO_SRAM
	test_ram_to_sram();
	#endif

	printf("Test finished\n");
	if (nfails)
		printf("%d failures\n", nfails);
	else
		printf("SUCCESS\n");
}
