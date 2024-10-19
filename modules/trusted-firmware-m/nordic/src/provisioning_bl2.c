/**
 * @file
 * @copyright 2024 Embeint Inc
 * @author Jordan Yates <jordan@embeint.com>
 *
 * SPDX-License-Identifier: LicenseRef-Embeint
 *
 * BL2 provisioning is concerned with the ROT public key for image validation only.
 * Since there is no private information in these public keys, compiling them into
 * the bootloader itself has no security implications.
 */

#include <stdint.h>
#include <string.h>

#include "tfm_plat_provisioning.h"
#include "tfm_plat_otp.h"

#include "bootutil/bootutil_log.h"

/* BL2 ROTPK OTP slots hold a hash of the DER encoded SubjectPublicKeyInfo of each public key
 * (SHA-384 for EC-P384, SHA-256 for EC-P256), matching how MCUboot validates the public key
 * embedded in each image. The default (insecure) key hashes are used to warn about dummy keys.
 */
#ifdef MCUBOOT_SIGN_EC384

/* bl2/ext/mcuboot/root-EC-P384.pem */
static const uint8_t bl2_default_rotpk_0[] = {
	0x85, 0xb7, 0xbd, 0x5f, 0x5d, 0xff, 0x9a, 0x03, 0xa9, 0x99, 0x27, 0xad,
	0xaf, 0x6c, 0xa6, 0xfe, 0xbd, 0xe8, 0x22, 0xc1, 0xa4, 0x80, 0x92, 0x83,
	0x24, 0xa8, 0xe6, 0x03, 0x23, 0x71, 0x5c, 0x57, 0x79, 0x46, 0x1c, 0x49,
	0x6a, 0x95, 0xae, 0xe8, 0xc4, 0xf9, 0x0b, 0x99, 0x77, 0x9f, 0x84, 0x8a,
};

/* bl2/ext/mcuboot/root-EC-P384_1.pem */
static const uint8_t bl2_default_rotpk_1[] = {
	0xae, 0x13, 0xb7, 0x1d, 0xae, 0x49, 0xa7, 0xb8, 0x9d, 0x4d, 0x8e, 0xe5,
	0x09, 0x5c, 0xb8, 0xd4, 0x5a, 0x32, 0xbd, 0x9c, 0x7d, 0x50, 0x1c, 0xd3,
	0xb8, 0xf8, 0x6c, 0xbc, 0x8b, 0x41, 0x43, 0x9b, 0x1b, 0x22, 0x5c, 0xc3,
	0x6a, 0x5b, 0xa8, 0x08, 0x1d, 0xf0, 0x71, 0xe0, 0xcb, 0xbc, 0x61, 0x92,
};

#else

/* bl2/ext/mcuboot/root-EC-P256.pem */
static const uint8_t bl2_default_rotpk_0[] = {
	0xe3, 0x04, 0x66, 0xf6, 0xb8, 0x47, 0x0c, 0x1f, 0x29, 0x07, 0x0b,
	0x17, 0xf1, 0xe2, 0xd3, 0xe9, 0x4d, 0x44, 0x5e, 0x3f, 0x60, 0x80,
	0x87, 0xfd, 0xc7, 0x11, 0xe4, 0x38, 0x2b, 0xb5, 0x38, 0xb6,
};

/* bl2/ext/mcuboot/root-EC-P256_1.pem */
static const uint8_t bl2_default_rotpk_1[] = {
	0x82, 0xa5, 0xb4, 0x43, 0x59, 0x48, 0x53, 0xd4, 0xbf, 0x0f, 0xdd,
	0x89, 0xa9, 0x14, 0xa5, 0xdc, 0x16, 0xf8, 0x67, 0x54, 0x82, 0x07,
	0xd7, 0x07, 0x7e, 0x74, 0xd8, 0x0c, 0x06, 0x3e, 0xfd, 0xa9,
};

#endif /* MCUBOOT_SIGN_EC384 */

#include BL2_ECDSA_PUBKEY_S
#include BL2_ECDSA_PUBKEY_NS

/* Generated key hashes must match the hash algorithm of the signature type */
_Static_assert(sizeof(bl2_rotpk_0) == sizeof(bl2_default_rotpk_0), "Unexpected ROTPK 0 size");
_Static_assert(sizeof(bl2_rotpk_1) == sizeof(bl2_default_rotpk_1), "Unexpected ROTPK 1 size");

void tfm_plat_provisioning_check_for_dummy_keys(void)
{
	if ((memcmp(bl2_default_rotpk_0, bl2_rotpk_0, sizeof(bl2_rotpk_0)) == 0) ||
	    (memcmp(bl2_default_rotpk_1, bl2_rotpk_1, sizeof(bl2_rotpk_1)) == 0)) {
		BOOT_LOG_WRN("%s%s%s%s", "\033[1;31m",
			     "This device was provisioned with dummy keys. ",
			     "This device is \033[1;1mNOT SECURE", "\033[0m");
	}
}

enum tfm_plat_err_t tfm_plat_provisioning_is_required(bool *provisioning_required)
{
	enum tfm_plat_err_t err;
	enum plat_otp_lcs_t lcs;

	if (provisioning_required == NULL) {
		return TFM_PLAT_ERR_INVALID_INPUT;
	}

	err = tfm_plat_otp_read(PLAT_OTP_ID_LCS, sizeof(lcs), (uint8_t *)&lcs);
	if (err != TFM_PLAT_ERR_SUCCESS) {
		return err;
	}

	*provisioning_required =
		lcs == PLAT_OTP_LCS_ASSEMBLY_AND_TEST || lcs == PLAT_OTP_LCS_PSA_ROT_PROVISIONING;
	return TFM_PLAT_ERR_SUCCESS;
}

enum tfm_plat_err_t provision_assembly_and_test(void)
{
	enum tfm_plat_err_t err;

	err = tfm_plat_otp_write(PLAT_OTP_ID_BL2_ROTPK_0, sizeof(bl2_rotpk_0), bl2_rotpk_0);
	if (err != TFM_PLAT_ERR_SUCCESS && err != TFM_PLAT_ERR_UNSUPPORTED) {
		return err;
	}
	err = tfm_plat_otp_write(PLAT_OTP_ID_BL2_ROTPK_1, sizeof(bl2_rotpk_1), bl2_rotpk_1);
	if (err != TFM_PLAT_ERR_SUCCESS && err != TFM_PLAT_ERR_UNSUPPORTED) {
		return err;
	}
	return TFM_PLAT_ERR_SUCCESS;
}

enum tfm_plat_err_t tfm_plat_provisioning_perform(void)
{
	enum plat_otp_lcs_t lcs;
	enum tfm_plat_err_t err;

	err = tfm_plat_otp_read(PLAT_OTP_ID_LCS, sizeof(lcs), (uint8_t *)&lcs);
	if (err != TFM_PLAT_ERR_SUCCESS) {
		return err;
	}

	BOOT_LOG_INF("Beginning BL2 provisioning (nRF)");

	if (lcs == PLAT_OTP_LCS_ASSEMBLY_AND_TEST) {
		err = provision_assembly_and_test();
		if (err != TFM_PLAT_ERR_SUCCESS) {
			BOOT_LOG_ERR("Provisioning failed");
			return err;
		}
	}

	return TFM_PLAT_ERR_SUCCESS;
}
