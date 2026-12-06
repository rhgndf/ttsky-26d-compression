/*
 * Simplified SPI SRAM model.  Powers up in SPI mode; 0x35 (SPI) enters and
 * 0xF5 (QPI) leaves QPI mode.  In QPI mode: 0xEB quad read (6 wait cycles)
 * and 0x38 quad write.  Any other command, or any access within 150 us of
 * power-up (time 0), stops the simulation.
 *
 * Copyright (C) 2019  Jeroen Domburg <jeroen@spritesmods.com>
 * All rights reserved.
 *
 * BSD 3-clause, see LICENSE.bsd
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the <organization> nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL <COPYRIGHT HOLDER> BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

`timescale 1ns/1ps

module spiram (
	input spi_clk,
	input spi_ncs,
	input [3:0] spi_sin,
	output reg [3:0] spi_sout
);

reg [7:0] mem [0:8*1024*1024-1];

reg [3:0] spi_sout_next;
always @(negedge spi_clk) begin
	spi_sout <= spi_sout_next;
end

integer state;
reg qpi;
reg [23:0] addr;
reg [7:0] cmd;
reg hinib;
integer i;
initial begin
	state = 0;
	qpi = 0;  // SPI mode after power-up
	for (i=0; i<8*1024*1024; i++) begin
		mem[i]=i & 'hff;
	end
end

always @(negedge spi_ncs)
	if ($realtime < 150000)
		$fatal(1, "psram: accessed at %0.1f us, within the 150 us power-up delay",
		       $realtime / 1000);

// CS_n high resets the command state at once, as on the real chip
always @(posedge spi_clk or posedge spi_ncs) begin
	if (spi_ncs) begin
		state <= 0;
		hinib <= 1;
	end else if (!qpi) begin
		// SPI mode: command bits on SI (SD0); only 0x35 is expected
		cmd <= {cmd[6:0], spi_sin[0]};
		if (state == 7) begin
			if ({cmd[6:0], spi_sin[0]} == 8'h35)
				qpi <= 1;
			else
				$fatal(1, "psram: unexpected SPI-mode cmd %h", {cmd[6:0], spi_sin[0]});
		end
		state <= state + 1;
	end else begin
		spi_sout_next <= 'hz;
		if (state==0) begin
			cmd[7:4]<=spi_sin;
		end else if (state==1) begin
			cmd[3:0]<=spi_sin;
			if ({cmd[7:4], spi_sin} == 8'hf5)
				qpi <= 0;
			else if ({cmd[7:4], spi_sin} != 8'heb && {cmd[7:4], spi_sin} != 8'h38)
				$fatal(1, "psram: unexpected QPI cmd %h", {cmd[7:4], spi_sin});
		end else if (state<8) begin
			addr <= {addr[19:0], spi_sin};
		end else if (cmd=='heb) begin //quad read, 6 wait cycles
			if (state>=13) begin
				if (hinib) begin
					spi_sout_next <= mem[addr][7:4];
					hinib <= 0;
				end else begin
					spi_sout_next <= mem[addr][3:0];
					hinib <= 1;
					addr <= addr + 1;
				end
			end
		end else begin  // 0x38 quad write
			if (hinib) begin
				mem[addr][7:4] <= spi_sin;
				hinib <= 0;
			end else begin
				mem[addr][3:0] <= spi_sin;
				hinib <= 1;
				addr <= addr + 1;
			end
		end
		state <= state + 1;
	end
end

endmodule
