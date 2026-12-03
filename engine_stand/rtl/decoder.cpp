#include "Vckp_decoder.h"

#include <cstdint>
#include <memory>

struct DecoderSample {
    uint32_t period_us_q8;
    uint32_t elapsed_us;
    uint8_t synced;
    uint8_t slot;
    uint8_t tooth_valid;
};

static void clock_tick(Vckp_decoder &decoder) {
    decoder.clk = 0;
    decoder.eval();
    decoder.clk = 1;
    decoder.eval();
}

extern "C" void *stand_ckp_new() noexcept {
    try {
        std::unique_ptr<Vckp_decoder> decoder(new Vckp_decoder);
        decoder->ckp = 0;
        decoder->reset = 1;
        clock_tick(*decoder);
        decoder->reset = 0;
        return decoder.release();
    } catch (...) {
        return nullptr;
    }
}

extern "C" void stand_ckp_free(void *handle) {
    auto *decoder = static_cast<Vckp_decoder *>(handle);
    if (decoder == nullptr) return;
    decoder->final();
    delete decoder;
}

extern "C" void stand_ckp_tick(void *handle, uint8_t ckp, DecoderSample *sample) {
    auto &decoder = *static_cast<Vckp_decoder *>(handle);
    decoder.ckp = ckp != 0;
    clock_tick(decoder);
    *sample = {decoder.period_us_q8, decoder.elapsed_us, decoder.synced, decoder.slot,
               decoder.tooth_valid};
}
