/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.navigation.indoor.fingerprint;

import org.junit.jupiter.api.Test;

import java.io.ObjectStreamClass;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class FingerprintEstimationExceptionTest {

    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() {
        var ex = new FingerprintEstimationException();
        assertNotNull(ex);

        ex = new FingerprintEstimationException("message");
        assertNotNull(ex);

        ex = new FingerprintEstimationException(new Exception());
        assertNotNull(ex);

        ex = new FingerprintEstimationException("message", new Exception());
        assertNotNull(ex);
    }

    /**
     * Checks that the serialized form version of {@link FingerprintEstimationException} remains the pinned one.
     */
    @Test
    void serialization_whenLookedUp_hasPinnedSerialVersionUid() {
        assertEquals(8948891739884974738L,
                ObjectStreamClass.lookup(FingerprintEstimationException.class).getSerialVersionUID());
    }
}
