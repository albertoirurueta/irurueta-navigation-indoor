/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.navigation.indoor.Beacon;
import com.irurueta.navigation.indoor.BeaconIdentifier;
import com.irurueta.navigation.indoor.RadioSource;
import java.util.List;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.mockito.Mockito.mock;

class LocatedRadioSourcesTest {

    private static final double FREQUENCY = 2.4e9;

    private static final double BROADCAST_POWER = -50.0;

    private static final double ESTIMATED_POWER = -60.0;

    private static final PowerEstimation POWER = new PowerEstimation(ESTIMATED_POWER, null, 2.0, null);

    @Test
    void located_whenUnsupportedSource_returnsNull() {
        final var source = mock(RadioSource.class);

        assertNull(LocatedRadioSources.located2D(source, new InhomogeneousPoint2D(), null));
        assertNull(LocatedRadioSources.located3D(source, new InhomogeneousPoint3D(), null));
    }

    @Test
    void withPower_whenUnsupportedSource_returnsNull() {
        final var source = mock(RadioSource.class);

        assertNull(LocatedRadioSources.withPower2D(source, new InhomogeneousPoint2D(), null, POWER, false));
        assertNull(LocatedRadioSources.withPower3D(source, new InhomogeneousPoint3D(), null, POWER, false));
    }

    @Test
    void withPower_whenBeaconPowerIsNotKept_usesEstimatedPower() {
        final var beacon = new Beacon(List.of(BeaconIdentifier.fromInt(1)), BROADCAST_POWER, FREQUENCY);

        final var located2D = LocatedRadioSources.withPower2D(
                beacon, new InhomogeneousPoint2D(), null, POWER, false);
        final var located3D = LocatedRadioSources.withPower3D(
                beacon, new InhomogeneousPoint3D(), null, POWER, false);

        assertEquals(ESTIMATED_POWER, located2D.getTransmittedPower(), 0.0);
        assertEquals(ESTIMATED_POWER, located3D.getTransmittedPower(), 0.0);
    }
}
