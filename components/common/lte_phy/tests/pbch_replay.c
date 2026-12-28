/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Replay pre-aligned 16 MS/s words through the public MIB decoder and the host S3 FFT. */
#include <stdio.h>
#include <stdlib.h>
#include "esp_sdr/dl_decode.h"
#include "lte_phy_internal.h"

int main(void)
{
	int32_t header[4];
	uint32_t words[16380];
	size_t bytes;
	int records = 0;
	while ((bytes = fread(header, 1, sizeof header, stdin))) {
		if (bytes != sizeof header) return 2;
		int pci = header[0], n = header[1], start = header[2], cfo = header[3];
		if (pci < 0 || pci > 503 || n <= 0 || n > 16380 || start < -15360 || start > 15360 ||
		    fread(words, sizeof *words, n, stdin) != (size_t)n) return 2;
		esp_sdr_dl_set_pci(pci);
		esp_sdr_dl_set_cfo(cfo);
		struct esp_sdr_mib m;
		int rc = esp_sdr_mib_decode(words, n, start, &m);
		if (rc < 0) return 1;
		printf("%d %d %d %d %d %d %d\n", rc, m.ok, m.nprb, m.phich_ext, m.phich_res, m.sfn, m.ports);
		records++;
	}
	return ferror(stdin) || !records;
}
