/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Test data of 3GPP TS 35.203 ("implementors' test data") for KASUMI, f8 and f9. Not copied from the specification itself (no download): read on the
 * web in two public test suites that name it as their source, 27 December 2026:
 *   github.com/mitshell/CryptoMobile, test/test_CM.py		(all 14)
 *   github.com/intel/intel-ipsec-mb v1.3, test/kasumi_test_vectors.h	(f8 and f9: the same ten)
 * Bits behind a message's last one are zero here, as in the first of the two. */
static const struct { const char *key, *in, *out; unsigned times; } kasumi_vectors[] = {
	{"2bd6459f82c5b300952c49104881ff48", "ea024714ad5c4d84", "df1f9b251c0bf45f", 1},
	{"8ce33e2cc3c0b5fc1f3de8a6dc66b1f3", "d3c5d592327fb11c", "de551988ceb2f9b7", 1},
	{"4035c6680af8c6d1a8ff8667b1714013", "62a540981ba6f9b7", "4592b0e78690f71b", 1},
	{"3a3b39b5c3f2376d69f7d546e5f85d43", "ca49c1c75771ab0b", "738bad4c4a690802", 50},
};
static const struct { const char *key; uint32_t count; unsigned bearer; bool down; unsigned bits; const char *in, *out; } f8_vectors[] = {
	{"2bd6459f82c5b300952c49104881ff48", 0x72a4f20f, 12, 1, 798,
	 "7ec61272743bf1614726446a6c38ced166f6ca76eb5430044286346cef130f92922b03450d3a9975e5bd2ea0eb55ad8e1b199e3ec4316020e9a1b285e762795359b7bdfd39bef4b2484583d5afe082aee638bf5fd5a606193901a08f4ab41aab9b134880",
	 "d1e2de70eef86c6964fb542bc2d460aabfaa10a4a093262b7d199e706fc2d4891553296910f3a973012682e41c4e2b02be2017b7253bbf9309de5819cb42e81956f4c99bc9765caf53b1d0bb8279826adbbc5522e915c120a618a5a7f5e897089339650c"},
	{"efa8b2229e720c2a7c36ea55e9605695", 0xe28bcf7b, 24, 0, 510,
	 "10111231e060253a43fd3f57e37607ab2827b599b6b1bbda37a8abcc5a8c550d1bfb2f494624fb50367fa36ce3bc68f11cf93b1510376b02130f812a9fa169d8",
	 "3deacc7c15821caa89eecade9b5bd3614bd0c8419d710385ddbe5849ef1bac5ae8b14a5b0a6741521eb4e00bb9ecf3e9f7ccb9cae74152d7f4e2a034b6ea00ec"},
	{"5acb1d644c0d51204ea5f1451010d852", 0xfa556b26, 3, 1, 120,
	 "ad9c441f890b38c457a49d421407e8",
	 "9bc92ca803c67b28a11a4bee5a0c25"},
	{"d3c5d592327fb11c4035c6680af8c6d1", 0x398a59b4, 5, 1, 253,
	 "981ba6824c1bfb1ab485472029b71d808ce33e2cc3c0b5fc1f3de8a6dc66b1f0",
	 "5bb9431bb1e98bd11b93db7c3d45136559bb86a295aa204ecbebf6f7a5101510"},
	{"6090eae04c83706eecbf652be8e36566", 0x72a4f20f, 9, 0, 837,
	 "40981ba6824c1bfb4286b299783daf442c099f7ab0f58d5c8e46b104f08f01b41ab485472029b71d36bd1a3d90dc3a41b46d51672ac4c9663a2be063da4bc8d2808ce33e2cccbfc634e1b259060876a0fbb5a437ebcc8d31c19e4454318745e3987645987a986f2cb0",
	 "ddb364dd2aaec24dff291957b78bad063ac579cd9041babe89fd195c0578cb9fde4217566178d20240206d07cfa619ec059f63514459fc10d42dc9934e56ebc0cbc60d4d2df174774cbdcd5da4a350317a7f12e1949471f8a295f272e68fc07159b07d8e2d26e45998"},
};
static const struct { const char *key; uint32_t count, fresh; bool down; unsigned bits; const char *in; uint32_t mac; } f9_vectors[] = {
	{"2bd6459f82c5b300952c49104881ff48", 0x38a6f056, 0x05d2ec49, 0, 189,
	 "6b227737296f393c8079353edc87e2e805d2ec49a4f2d8e0", 0xf63bd72c},
	{"d42f682428201cafcd9f97945e6de7b7", 0x3edc87e2, 0xa4f2d8e2, 1, 254,
	 "b5924384328a4ae00b737109f8b6c8dd2b4db63dd533981ceb19aad52a5b2bc0", 0xa9daf1ff},
	{"fdb9cfdf28936cc483a31869d81b8fab", 0x36af6144, 0x9838f03a, 1, 319,
	 "5932bc0ace2b0aba33d8ac188ac54f346fad10bf9dee2920b43bd0c53a915cb7df6caa72053abff2", 0x1537d316},
	{"c736c6aab22bfff91e2698d2e22ad57e", 0x14793e41, 0x0397e8fd, 1, 384,
	 "d0a7d463df9fb2b278833fa02e235aa172bd970c1473e12907fb648b6599aaa0b24a038665422b20a499276a50427009", 0xdd7dfadd},
	{"f4ebec69e73eaf2eb2cf6af4b3120ffd", 0x296f393c, 0x6b227737, 1, 1000,
	 "10bfff839e0c71658dbb2d1707e145724f41c16f48bf403c3b18e38fd5d1663b6f6d900193e3cea8bb4f1b4f5be822032232a78d7d75238d5e6daecd3b4322cf59bc7ea84ab18811b5bfb7bc553f4fe44478ce287a14879990d18d12ca79d2c855149021cd5ce8ca0371ca04fcce143e3d7cfee94585b5885cac46068b", 0xc383839d},
};
