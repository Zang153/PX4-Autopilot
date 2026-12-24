#pragma once

#include <stdint.h>

namespace mc_uav_delta::policy_bank
{

struct Entry {
	char filename[sizeof("S17_final.tar")];
	uint32_t crc32;
};

// Slot 0 keeps the historical user-supplied archive. Slots 1..74 pin the exact bank_v1 tar bytes.
inline constexpr Entry entries[] = {
	{"policy.tar", 0},
	{"P01_best.tar", 0x8d5a3d8au},
	{"P01_final.tar", 0x730ad2b7u},
	{"P02_best.tar", 0x419342d0u},
	{"P02_final.tar", 0x77707b4cu},
	{"P03_best.tar", 0x8494b7a2u},
	{"P03_final.tar", 0x994e4cc8u},
	{"P04_best.tar", 0x3d435a57u},
	{"P04_final.tar", 0x51b2e6e6u},
	{"P05_best.tar", 0x7c562b76u},
	{"P05_final.tar", 0xc4584068u},
	{"S02_best.tar", 0x6ee3b59fu},
	{"S02_final.tar", 0x2a4510e7u},
	{"S03_best.tar", 0x94743044u},
	{"S03_final.tar", 0xd291c287u},
	{"S04_best.tar", 0x4fa39e23u},
	{"S04_final.tar", 0x823c53e9u},
	{"S05_best.tar", 0x1d8b2269u},
	{"S05_final.tar", 0x0b9103e9u},
	{"S06_best.tar", 0x42824e43u},
	{"S06_final.tar", 0xdda3d055u},
	{"S07_best.tar", 0x1ba9c4aau},
	{"S07_final.tar", 0x3166d65bu},
	{"S08_best.tar", 0xfc847cb0u},
	{"S08_final.tar", 0x576f8b47u},
	{"S09_best.tar", 0x954ca9a4u},
	{"S09_final.tar", 0x803889b2u},
	{"S10_best.tar", 0xfc8c52c5u},
	{"S10_final.tar", 0x40758b3bu},
	{"S11_best.tar", 0xaff0c6d7u},
	{"S11_final.tar", 0x5a06f225u},
	{"S12_best.tar", 0xe89395fdu},
	{"S12_final.tar", 0x65c41df8u},
	{"S13_best.tar", 0x56a5f82bu},
	{"S13_final.tar", 0x31a69b14u},
	{"S14_best.tar", 0x64ccfa09u},
	{"S14_final.tar", 0xdd8ce74du},
	{"S15_best.tar", 0x84522509u},
	{"S15_final.tar", 0x3dac6333u},
	{"S16_best.tar", 0x631f116du},
	{"S16_final.tar", 0x393d4e5fu},
	{"S17_best.tar", 0x4d42e7d8u},
	{"S17_final.tar", 0x8e5c9014u},
	{"S25_best.tar", 0xa8d960b4u},
	{"S25_final.tar", 0x7d7d48bbu},
	{"S26_best.tar", 0x74a4ff24u},
	{"S26_final.tar", 0x1ade9adeu},
	{"C01_best.tar", 0xa227633eu},
	{"C01_final.tar", 0xe6fca809u},
	{"P06_best.tar", 0x9fcdf12au},
	{"P06_final.tar", 0x711187fdu},
	{"S28_best.tar", 0xe20e9232u},
	{"S28_final.tar", 0x64459444u},
	{"S29_best.tar", 0x0363688au},
	{"S29_final.tar", 0xd7eac311u},
	{"S30_best.tar", 0x79b26668u},
	{"S30_final.tar", 0xfb24e07au},
	{"S27_best.tar", 0x97afba5fu},
	{"S27_final.tar", 0xfe93abccu},
	{"S31_best.tar", 0x97c270adu},
	{"S31_final.tar", 0x32162f7bu},
	{"S35_best.tar", 0xface7982u},
	{"S35_final.tar", 0xde311e1bu},
	{"S36_best.tar", 0x6a2f36c0u},
	{"S36_final.tar", 0x84ac5cc8u},
	{"S34_best.tar", 0x2f43cccbu},
	{"S34_final.tar", 0x491cd266u},
	{"S33_best.tar", 0x733fbdebu},
	{"S33_final.tar", 0x8a46ca3fu},
	{"S32_best.tar", 0xb8eca974u},
	{"S32_final.tar", 0x87313a6fu},
	{"S49_best.tar", 0x787c5928u},
	{"S49_final.tar", 0x2c816309u},
	{"S46_best.tar", 0x47b577ddu},
	{"S46_final.tar", 0x15b16f90u},
};

static_assert(sizeof(entries) / sizeof(entries[0]) == 75);

inline constexpr const Entry *lookup(int32_t slot)
{
	return slot >= 0 && static_cast<unsigned>(slot) < sizeof(entries) / sizeof(entries[0]) ? &entries[slot] : nullptr;
}

} // namespace mc_uav_delta::policy_bank
