#!/bin/bash
# switches the code from road runner to pedro pathing 3.0
# run from anywhere: bash pedro-switch/switch.sh
set -e
cd "$(dirname "$0")/.."
TC=TeamCode/src/main/java/org/firstinspires/ftc/teamcode

# the pedro opmodes were made from saved copies of the road runner ones
# stops before touching anything if a road runner one changed since then
CHANGED=0
for F in autons/AutoRedRight:Autons teleops/TeleTest:TeleOp; do
  SAVED=pedro-switch/${F%%:*}
  NAME=$(basename "$SAVED")
  if ! diff -u $SAVED.roadrunner.txt $TC/${F##*:}/$NAME.java; then
    echo "$NAME changed since the pedro version was made, copy the changes above into $SAVED.java and update the .txt"
    CHANGED=1
  fi
done
if [ $CHANGED = 1 ]; then
  echo "nothing was switched"
  exit 1
fi

# gradle: swap road runner for pedro, bump sloth to the version pedro needs
python3 - <<'PY'
p = 'TeamCode/build.gradle'
s = open(p).read()
start = s.index('    implementation("com.acmerobotics.roadrunner:ftc')
end = s.index('    implementation "com.acmerobotics.slothboard')
s = s[:start] + "    implementation 'com.pedropathing:revhub:3.0.2'\n    implementation 'com.pedropathing:tuning:1.0.3'\n\n" + s[end:]
s = s.replace("dev.frozenmilk:Load:0.2.4", "dev.frozenmilk:Load:0.3.2")
s = s.replace("dev.frozenmilk.sinister:Sloth:0.2.4", "dev.frozenmilk.sinister:Sloth:0.3.2")
s = s.replace("slothboard:dashboard:0.2.4+0.5.1", "slothboard:dashboard:0.3.2+0.6.0")
open(p, 'w').write(s)
PY

# remove road runner files
git rm -q -r -f --ignore-unmatch $TC/Drawing.java $TC/Localizer.java $TC/MecanumDrive.java \
  $TC/OTOSLocalizer.java $TC/PinpointLocalizer.java $TC/TankDrive.java \
  $TC/ThreeDeadWheelLocalizer.java $TC/TwoDeadWheelLocalizer.java $TC/Messages $TC/Tuning
rm -rf $TC/Drawing.java $TC/Localizer.java $TC/MecanumDrive.java $TC/OTOSLocalizer.java \
  $TC/PinpointLocalizer.java $TC/TankDrive.java $TC/ThreeDeadWheelLocalizer.java \
  $TC/TwoDeadWheelLocalizer.java $TC/Messages $TC/Tuning

# add pedro config and tuners
cp -r pedro-switch/pedro $TC/

# opmodes: swap in the pedro versions
cp pedro-switch/teleops/TeleTest.java $TC/TeleOp/TeleTest.java
cp pedro-switch/autons/AutoRedRight.java $TC/Autons/AutoRedRight.java

# turret: road runner pose types to pedro ones
perl -pi -e '
  s/import com\.acmerobotics\.roadrunner\.Pose2d;/import com.pedropathing.math.Pose;/;
  s/import com\.acmerobotics\.roadrunner\.PoseVelocity2d;/import com.pedropathing.math.Twist;/;
  s/\bPoseVelocity2d\b/Twist/g; s/\bPose2d\b/Pose/g;
  s/\.position\.x/.x()/g; s/\.position\.y/.y()/g; s/\.heading\.toDouble\(\)/.heading()/g;
  s/robotVel\.angVel/robotVel.omega/g; s/robotVel\.linearVel\.x/robotVel.vx/g; s/robotVel\.linearVel\.y/robotVel.vy/g;
  s|same coordinates as road runner|field center is 0,0, same as the follower pose|;
' $TC/ProgrammingBoards/Turret.java

# anything still using road runner gets listed here
if grep -rln "acmerobotics.roadrunner\|MecanumDrive" $TC; then
  echo "^ these files still use road runner, fix them before building"
else
  echo "switched to pedro, no road runner left"
fi
