// Copyright 2022 Laboratory for Underwater Systems and Technologies (LABUST)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using Geometry;
using Marus.Core;
using Marus.Networking;
using Marus.Sensors.Primitive;
using Sensorstreaming;
using Std;
using UnityEngine;
using static Sensorstreaming.SensorStreaming;

namespace Marus.Sensors.ROS
{

    [RequireComponent(typeof(DvlSensor))]
    public class DvlROS : SensorStreamer<SensorStreamingClient, DvlStreamingRequest>
    {
        DvlSensor sensor;
        new void Start()
        {
            sensor = GetComponent<DvlSensor>();
            StreamSensor(sensor,
                streamingClient.StreamDvlSensor);
            base.Start();
        }

        protected override DvlStreamingRequest ComposeMessage()
        {
            var dvlOut = new TwistWithCovarianceStamped
            {
                Header = new Header()
                {
                    FrameId = sensor.frameId,
                    Timestamp = TimeHandler.Instance.TimeDouble
                },
                Twist = new TwistWithCovariance
                {
                    Twist = new Twist
                    {
                        Linear = sensor.groundVelocity.Unity2Body().AsMsg(),

                        // ANGULAR CARRIES ALTITUDE, NOT ANGULAR VELOCITY.
                        //
                        // DvlSensor already computes altitude from its four RangeSensor beams,
                        // but DvlStreamingRequest has room for nothing except this Twist, and
                        // extending the proto would mean forking grpc_ros_adapter (it enters
                        // sim_image via a plain git clone, no patch hook) plus an image rebuild.
                        //
                        // A DVL measures linear velocity only, so angular was already dead on
                        // every leg of this path: nothing sets it here, dataTransformer stamps
                        // its covariance at 1e6, and ekf.yaml's odom1_config leaves every
                        // angular row false. Reusing X therefore costs no extra message, no
                        // extra stream and no adapter change. dataTransformer reads it back out
                        // and republishes it as the SimpleDistance the real altimeter emits.
                        Angular = new Geometry.Vector3 { X = AltitudeOrZero() }
                    }
                }
            };
            dvlOut.Twist.Covariance.AddRange(sensor.velocityCovariance);

            return new DvlStreamingRequest
            {
                Address = address,
                Data = dvlOut
            };
        }

        /// <summary>
        /// DvlSensor.altitude, or 0 when there is no bottom lock.
        ///
        /// RangeSensor.range is Single.NaN when its raycast misses (past maxRange, or over a
        /// gap). DvlSensor compares each beam with `if (beams[i].range &lt; altitude)`, and every
        /// comparison against NaN is false - so with all four beams missing, altitude is left at
        /// its Single.MaxValue seed. Publishing 3.4e38 as an altitude would poison anything
        /// downstream, so a lost bottom lock is reported as 0, which is what the consumers
        /// already treat as "no reading".
        /// </summary>
        float AltitudeOrZero()
        {
            float a = sensor.altitude;
            return (float.IsNaN(a) || float.IsInfinity(a) || a >= float.MaxValue * 0.5f) ? 0f : a;
        }
    }
}