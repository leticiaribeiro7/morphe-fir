// controlador de fluxo que gerencia como as 1024 amostras transitam da RAM de entrada > núcleo FIR > RAM de saída dentro da FPGA

// =============================================================================
// fir.v -- Envoltório do Filtro FIR utilizando os controladores de memória
// (memory_read_controller.v e memory_write_controller.v) padrão do Morphe.
// =============================================================================
`timescale 1 ns / 1 ps

module fir #(
    parameter DATA_WIDTH  = 32,
    parameter N_SAMPLES   = 1024,
    parameter ADDR_N_BITS = 10,
    parameter NUM_TAPS    = 407   // padrao; o ghrd_top.v passa FIR_NUM_TAPS
)(
    input  wire                      clk,
    input  wire                      reset_n,
    input  wire                      start,
    output reg                       done,
    
    // Controle manual das janelas e bypass via Switches físicos
    input  wire [1:0]                janela_sel,    // Conectado aos SW[2:1]
    input  wire                      filter_enable, // Conectado ao SW[0]

    // Interface com a RAM de Entrada (s1) - Leitura
    input  wire [DATA_WIDTH-1:0]     ram_in_readdata,
    output wire [ADDR_N_BITS-1:0]    ram_in_address,
    output wire                      ram_in_chipselect,
    output wire                      ram_in_clken,
    output wire                      ram_in_write,

    // Interface com a RAM de Saída (s1) - Escrita
    output wire [ADDR_N_BITS-1:0]    ram_out_address,
    output wire [DATA_WIDTH-1:0]     ram_out_wdata,
    output wire                      ram_out_chipselect,
    output wire                      ram_out_clken,
    output wire                      ram_out_write,

    output wire [2:0]                debug_state
);

    // -------------------------------------------------------------------------
    // 1. Detecção da Borda de Subida do Sinal start
    // -------------------------------------------------------------------------
    reg start_d;
    wire start_pulse = start & ~start_d;

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            start_d <= 1'b0;
        else
            start_d <= start;
    end

    // -------------------------------------------------------------------------
    // 2. Máquina de Estados (FSM)
    // -------------------------------------------------------------------------
    localparam [2:0] S_IDLE       = 3'd0;
    localparam [2:0] S_READ       = 3'd1;
    localparam [2:0] S_WAIT_READ  = 3'd2;
    localparam [2:0] S_EXEC       = 3'd3;
    localparam [2:0] S_WAIT_EXEC  = 3'd4;   // espera o núcleo (MAC sequencial, ~NUM_TAPS ciclos)
    localparam [2:0] S_WRITE      = 3'd5;
    localparam [2:0] S_WAIT_WRITE = 3'd6;
    localparam [2:0] S_DONE       = 3'd7;

    reg [2:0] state;
    reg [ADDR_N_BITS-1:0] n;

    // Sinais para os controladores de memória
    reg  rd_start;
    wire [DATA_WIDTH-1:0] x_data;
    wire rd_done;

    reg  wr_start;
    reg  [DATA_WIDTH-1:0] wr_data;
    wire wr_done;

    // Sinais do núcleo FIR
    reg  sample_valid;
    wire signed [DATA_WIDTH-1:0] y_fir;
    wire y_valid;

    // -------------------------------------------------------------------------
    // 3. Instanciação do Núcleo FIR (fir_core_multijanela)
    // -------------------------------------------------------------------------
    fir_core_multijanela #(
        .DATA_WIDTH(DATA_WIDTH),
        .NUM_TAPS(NUM_TAPS)
    ) u_fir_core (
        .clk           (clk),
        .reset_n       (reset_n),
        .sample_valid  (sample_valid),
        .janela_sel    (janela_sel),
        .filter_enable (filter_enable),
        .x_in          (x_data),
        .y_out         (y_fir),
        .y_valid       (y_valid)
    );

    // -------------------------------------------------------------------------
    // 4. Lógica de Controle da FSM
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state        <= S_IDLE;
            done         <= 1'b0;
            n            <= 0;
            rd_start     <= 1'b0;
            wr_start     <= 1'b0;
            sample_valid <= 1'b0;
            wr_data      <= {DATA_WIDTH{1'b0}};
        end else begin
            rd_start     <= 1'b0;
            wr_start     <= 1'b0;
            sample_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    done <= 1'b0;
                    if (start_pulse) begin
                        n     <= 0;
                        state <= S_READ;
                    end
                end

                S_READ: begin
                    rd_start <= 1'b1;
                    state    <= S_WAIT_READ;
                end

                S_WAIT_READ: begin
                    if (rd_done) begin
                        state <= S_EXEC;
                    end
                end

                S_EXEC: begin
                    // Injeta a amostra no núcleo FIR
                    sample_valid <= 1'b1;
                    state        <= S_WAIT_EXEC;
                end

                S_WAIT_EXEC: begin
                    // O núcleo avisa com y_valid quando y[n] está pronto
                    if (y_valid) begin
                        wr_data <= y_fir;
                        state   <= S_WRITE;
                    end
                end

                S_WRITE: begin
                    wr_start <= 1'b1;
                    state    <= S_WAIT_WRITE;
                end

                S_WAIT_WRITE: begin
                    if (wr_done) begin
                        if (n == N_SAMPLES - 1) begin
                            state <= S_DONE;
                        end else begin
                            n     <= n + 1'b1;
                            state <= S_READ;
                        end
                    end
                end

                S_DONE: begin
                    done <= 1'b1;
                    if (!start)
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 5. Instanciação dos Controladores de Memória Padrão do Morphe (já prontos)
    // -------------------------------------------------------------------------
    memory_read_controller #(
        .DATA_WIDTH         (DATA_WIDTH),
        .MEM_ADDRESS_N_BITS (ADDR_N_BITS)
    ) u_rd_in (
        .clk           (clk),
        .reset_n       (reset_n),
        .start_read    (rd_start),
        .sram_readdata (ram_in_readdata),
        .data_addr     (n),
        .mem_write     (ram_in_write),
        .data_out      (x_data),
        .mem_address   (ram_in_address),
        .read_done     (rd_done),
        .clken         (ram_in_clken),
        .chipselect    (ram_in_chipselect)
    );

    memory_write_controller #(
        .DATA_WIDTH         (DATA_WIDTH),
        .MEM_ADDRESS_N_BITS (ADDR_N_BITS)
    ) u_wr_out (
        .clk          (clk),
        .reset_n      (reset_n),
        .start_write  (wr_start),
        .data_in_addr (n),
        .data_in      (wr_data),
        .write_done   (wr_done),
        .mem_address  (ram_out_address),
        .mem_wdata    (ram_out_wdata),
        .mem_write    (ram_out_write),
        .clken        (ram_out_clken),
        .chipselect   (ram_out_chipselect)
    );

    assign debug_state = state;

endmodule
