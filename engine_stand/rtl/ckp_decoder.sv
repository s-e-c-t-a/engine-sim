// Conditioned rising-edge input for the synthetic test-i4-60-2 wheel.
// After synchronous reset, each clock samples one 100 us stand boundary.
module ckp_decoder (
    input  logic        clk,
    input  logic        reset,
    input  logic        ckp,
    output logic        synced,
    output logic [5:0]  slot,
    output logic        tooth_valid,
    output logic [31:0] period_us_q8,
    output logic [31:0] elapsed_us
);
    localparam logic [31:0] STEP_US = 100;
    localparam logic [31:0] MAX_SILENCE_US = 150000;
    localparam logic [5:0] LAST_TOOTH = 57;
    localparam logic [5:0] NO_SLOT = 63;

    logic have_sample, last_level, have_rise;
    logic [2:0] normal_count;  // Saturates at four, the gap qualification count.

    wire rise = have_sample && !last_level && ckp;
    wire [31:0] interval_us = elapsed_us + STEP_US;
    wire [31:0] interval_q8 = interval_us << 8;

    // Cross-multiply the strict ratio tests to keep fractional precision.
    // Intervals are bounded by MAX_SILENCE_US + STEP_US before scaling.
    wire normal_tooth = interval_q8 * 20 > period_us_q8 * 11 &&
                        interval_q8 * 20 < period_us_q8 * 31;
    wire plausible_gap = interval_q8 * 10 > period_us_q8 * 23 &&
                         interval_q8 * 10 < period_us_q8 * 38;
    wire expired = interval_us > MAX_SILENCE_US ||
                   (period_us_q8 != 0 &&
                    interval_q8 * 2 > period_us_q8 * 9 + 2 * (STEP_US << 8));

    always_ff @(posedge clk) begin
        have_sample <= !reset;
        last_level <= ckp;
        tooth_valid <= 1'b0;

        if (reset || !have_rise || expired) begin
            // A rise on the timeout boundary starts a fresh measurement.
            have_rise <= !reset && rise;
            synced <= 1'b0;
            slot <= NO_SLOT;
            elapsed_us <= 0;
            period_us_q8 <= 0;
            normal_count <= 0;
        end else if (rise) begin
            elapsed_us <= 0;
            if (normal_tooth) begin
                // 60% previous estimate + 40% interval, rounded to 1/256 us.
                period_us_q8 <= (3 * period_us_q8 + 2 * interval_q8 + 2) / 5;
                if (normal_count < 4)
                    normal_count <= normal_count + 1'b1;
                if (slot == LAST_TOOTH) begin
                    slot <= NO_SLOT;
                    synced <= 1'b0;
                end else if (slot != NO_SLOT) begin
                    slot <= slot + 1'b1;
                    tooth_valid <= synced;
                end
            end else if (normal_count >= 4 && plausible_gap) begin
                // A second gap after exactly 57 ordinary teeth confirms sync.
                synced <= slot == LAST_TOOTH;
                tooth_valid <= slot == LAST_TOOTH;
                slot <= 0;
                period_us_q8 <= (interval_q8 + 1) / 3;
                normal_count <= 0;
            end else begin
                period_us_q8 <= interval_q8;
                normal_count <= 0;
                slot <= NO_SLOT;
                synced <= 1'b0;
            end
        end else begin
            elapsed_us <= interval_us;
        end
    end
endmodule
