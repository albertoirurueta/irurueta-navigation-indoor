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
package com.irurueta.navigation.indoor.position;

import com.irurueta.navigation.LockedException;
import java.util.stream.Stream;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.spy;

class QualityScoredRobustPositionEstimatorLockedTest {

    @ParameterizedTest
    @MethodSource("estimators")
    void setSourceQualityScores_whenLocked_throwsLockedException(final RobustPositionEstimator<?, ?, ?> estimator) {
        final var locked = spy(estimator);
        doReturn(true).when(locked).isLocked();

        assertThrows(LockedException.class, () -> locked.setSourceQualityScores(null));
    }

    @ParameterizedTest
    @MethodSource("estimators")
    void setFingerprintReadingsQualityScores_whenLocked_throwsLockedException(
            final RobustPositionEstimator<?, ?, ?> estimator) {
        final var locked = spy(estimator);
        doReturn(true).when(locked).isLocked();

        assertThrows(LockedException.class, () -> locked.setFingerprintReadingsQualityScores(null));
    }

    private static Stream<RobustPositionEstimator<?, ?, ?>> estimators() {
        return Stream.of(
                new PROMedSRobustMixedPositionEstimator2D(), new PROMedSRobustMixedPositionEstimator3D(),
                new PROSACRobustMixedPositionEstimator2D(), new PROSACRobustMixedPositionEstimator3D(),
                new PROMedSRobustRangingAndRssiPositionEstimator2D(),
                new PROMedSRobustRangingAndRssiPositionEstimator3D(),
                new PROSACRobustRangingAndRssiPositionEstimator2D(),
                new PROSACRobustRangingAndRssiPositionEstimator3D());
    }
}
