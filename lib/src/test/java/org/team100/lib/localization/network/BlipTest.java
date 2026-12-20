package org.team100.lib.localization.network;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.nio.ByteBuffer;

import org.junit.jupiter.api.Test;

public class BlipTest {
    /** Does the struct actually contain everything? */
    @Test
    void test0() {
        Blip b = new Blip(1, 2,
                3, 4,
                5, 6, 7, 8,
                9, 10,
                11, 12, 13, 14,
                15, 16,
                17, 18, 19, 20,
                21, 22,
                23, 24, 25, 26);
        ByteBuffer bb = ByteBuffer.allocate(Blip.struct.getSize());
        Blip.struct.pack(bb, b);
        bb.flip();
        Blip b1 = Blip.struct.unpack(bb);
        assertEquals(1, b1.timestamp);
        assertEquals(2, b1.id);
        // ...
        assertEquals(26, b1.fix3.c22);

    }

}
