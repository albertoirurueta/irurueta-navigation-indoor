/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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

/**
 * Estimated transmitted power and path-loss exponent of a radio source.
 *
 * @param transmittedPowerdBm      estimated transmitted power expressed in dBm's, null if unknown.
 * @param transmittedPowerVariance variance of the estimated transmitted power, null if unknown.
 * @param pathLossExponent         estimated path-loss exponent.
 * @param pathLossExponentVariance variance of the estimated path-loss exponent, null if unknown.
 */
record PowerEstimation(
        Double transmittedPowerdBm, Double transmittedPowerVariance,
        double pathLossExponent, Double pathLossExponentVariance) {

    /**
     * Gets standard deviation of the estimated transmitted power.
     *
     * @return standard deviation or null if unknown.
     */
    Double transmittedPowerStandardDeviation() {
        return standardDeviation(transmittedPowerVariance);
    }

    /**
     * Gets standard deviation of the estimated path-loss exponent.
     *
     * @return standard deviation or null if unknown.
     */
    Double pathLossExponentStandardDeviation() {
        return standardDeviation(pathLossExponentVariance);
    }

    /**
     * Converts a variance into a standard deviation.
     *
     * @param variance variance or null.
     * @return standard deviation or null.
     */
    private static Double standardDeviation(final Double variance) {
        return variance != null ? Math.sqrt(variance) : null;
    }
}
