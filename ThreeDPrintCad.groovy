import com.neuronrobotics.bowlerstudio.creature.ICadGenerator
import com.neuronrobotics.bowlerstudio.creature.ICachedCadGenerator
import com.neuronrobotics.bowlerstudio.creature.MobileBaseCadManager
import com.neuronrobotics.bowlerstudio.physics.TransformFactory
import com.neuronrobotics.bowlerstudio.scripting.cadoodle.PrintedPartPhysicalMetadata
import com.neuronrobotics.bowlerstudio.vitamins.Vitamins
import com.neuronrobotics.sdk.addons.kinematics.DHLink
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.VitaminFrame
import com.neuronrobotics.sdk.addons.kinematics.VitaminLocation
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR
import com.neuronrobotics.sdk.addons.kinematics.math.RotationNR

import eu.mihosoft.vrl.v3d.CSG
import eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance
import eu.mihosoft.vrl.v3d.Cube
import eu.mihosoft.vrl.v3d.Cylinder
import eu.mihosoft.vrl.v3d.Sphere
import eu.mihosoft.vrl.v3d.Vector3d
import eu.mihosoft.vrl.v3d.Transform
import eu.mihosoft.vrl.v3d.Plane
import eu.mihosoft.vrl.v3d.Polygon
import eu.mihosoft.vrl.v3d.ext.org.poly2tri.PolygonUtil
import com.neuronrobotics.manifold3d.CSGManifold3d
import com.neuronrobotics.sdk.common.Log
import javafx.scene.transform.Affine
import javafx.scene.paint.Color
import javax.vecmath.Matrix4d


class SliceProfileExtrusion {
	CSG requireGeometry(CSG shape) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Slice extrusion returned no geometry")
		return shape
	}

	CSG build(List profiles, double length, CSGManifold3d backend,
			Closure extrude = { profile, depth -> extrudeProfile(profile, depth) },
			Closure combine = { a, b, subtract, engine -> subtract ? engine.difference(a, b) : engine.union(a, b) }) {
		if (profiles == null || profiles.isEmpty())
			throw new IllegalArgumentException("Cannot extrude an empty slice")
		if (!Double.isFinite(length) || length <= 0)
			throw new IllegalArgumentException("Slice extrusion depth must be finite and positive")
		def rings = profiles.collect { profile ->
			def points = profile.getPoints()
			double area = 0
			for (int j = 0; j < points.size(); j++) {
				def a = points[j]
				def b = points[(j + 1) % points.size()]
				area += a.x * b.y - b.x * a.y
			}
			if (points.size() < 3 || !Double.isFinite(area) || area == 0)
				throw new IllegalArgumentException("Invalid slice contour")
			[area: area, profile: area > 0 ? profile : profile.flipped()]
		}.sort { a, b -> Math.abs(b.area) <=> Math.abs(a.area) }
		if (rings[0].area < 0)
			throw new IllegalArgumentException("Slice has no enclosing exterior contour")
		CSG channel = requireGeometry(extrude(rings[0].profile, length))
		// Enclosing contours precede holes and nested islands;
		for (int i = 1; i < rings.size(); i++) {
			CSG solid = requireGeometry(extrude(rings[i].profile, length))
			channel = requireGeometry(combine(channel, solid, rings[i].area < 0, backend))
		}
		return channel
	}

	CSG extrudeProfile(Polygon profile, double length) {
		// Build caps and sides explicitly; propagate triangulation errors instead of returning a placeholder cube;
		Transform rise = new Transform().movez(length)
		def faces = []
		for (Polygon triangle : PolygonUtil.triangulatePolygon(profile)) {
			faces.add(triangle.flipped())
			faces.add(triangle.transformed(rise))
		}
		def bottom = profile.getPoints()
		def top = profile.transformed(rise).getPoints()
		for (int i = 0; i < bottom.size(); i++) {
			int next = (i + 1) % bottom.size()
			faces.add(Polygon.fromPoints([bottom[next], top[i], bottom[i]]))
			faces.add(Polygon.fromPoints([bottom[next], top[next], top[i]]))
		}
		return requireGeometry(new CSG(faces))
	}
}

class ServoInsertionCutter {
	final SliceProfileExtrusion profileExtrusion = new SliceProfileExtrusion()
	ArrayList<CSG> build(CSG servo, Closure flangeEdge, Closure slice = { solid, plane, backend -> backend.sliceAtZero(solid, plane, 0d) },
			Closure extrude = { profile, length -> profileExtrusion.extrudeProfile(profile, length) },
			Closure combine = { a, b, subtract, backend -> subtract ? backend.difference(a, b) : backend.union(a, b) }) {
		String stage = "mounting flange endpoint"
		try {
			double length = flangeEdge()
			if (!Double.isFinite(length) || length <= 0)
				throw new IllegalArgumentException("Servo mounting flange endpoint must be finite and positive: " + length)
			// This library maps local +Z to world +X with rotY(-90);
			Transform plane = new Transform().rotY(-90)
			stage = "YZ slice at X=0"
			def backend = new CSGManifold3d()
			def profiles = slice(servo, plane, backend)
			if (profiles == null || profiles.isEmpty())
				throw new IllegalArgumentException("Empty servo slice: YZ plane at X=0 produced no contours")
			stage = "slice contour extrusion"
			CSG channel = profileExtrusion.build(profiles, length, backend, extrude, combine)
			stage = "channel placement"
			channel = requireGeometry(channel.transformed(plane))
			stage = "subtract servo from extrusion"
			CSG clearance = requireGeometry(combine(channel, servo, true, backend))
			Log.debug("Servo insertion cutter: " + profiles.size() + " YZ contours at X=0; +X extrusion=" + length
				+ "; servo triangles=" + servo.getTriCount() + "; channel triangles=" + channel.getTriCount()
				+ "; clearance triangles=" + clearance.getTriCount() + "; returning two separate objects")
			return [servo, clearance]
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			reportFailure("Servo insertion cutter failed during " + stage + "; retaining servo-only hole geometry", error)
			return [servo]
		}
	}

	double mountingFlangeEdge(Map dimensions) {
		double thin = dimensions.servoThinDimentionThickness
		double thick = dimensions.servoThickDimentionThickness
		double flange = dimensions.flangeLongDimention
		if (![thin, thick, flange].every { Double.isFinite(it) && it > 0 } || flange < thick)
			throw new IllegalArgumentException("Invalid servo body or mounting flange dimensions: " + [thin, thick, flange])
		// Match servoFactory's shaft origin; rotz(90) maps its +Y flange edge to +X;
		return thin / 2 + (flange - thick) / 2
	}

	void reportFailure(String message, Throwable error) {
		int previousLevel = Log.getMinimumPrintLevel()
		Log.enableErrorPrint()
		Log.setMinimumPrintLevel(Math.min(previousLevel, Log.getMinimumPrintLevel()))
		Log.error(message)
		Log.error(error)
	}

	private CSG requireGeometry(CSG solid) {
		if (solid == null || solid.getTriCount() == 0)
			throw new IllegalStateException("Geometry operation returned no polygons")
		return solid
	}


}

class NamedVitaminPair {
	List<VitaminLocation> update(def holder, VitaminFrame frame, String screwType, String screwSize,
			String prefix, List<Map> targets) {
		if (targets.size() != 2 || targets.collect { it.name }.toSet().size() != 2
				|| !targets.every { it.name.startsWith(prefix) })
			throw new IllegalArgumentException("Vitamin pair requires two distinct owned names")
		List<VitaminLocation> result = []
		boolean wasPaused = holder.isPauseEvents()
		holder.setPauseEvents(true)
		try {
			for (def target : targets) {
				VitaminLocation screw = holder.getVitamins().find { it.getName() == target.name }
				if (screw == null) {
					screw = new VitaminLocation(false, target.name, screwType, screwSize, target.pose)
					screw.setFrame(frame)
					holder.addVitamin(screw)
				} else {
					if (screw.getType() != screwType) screw.setType(screwType)
					if (screw.getSize() != screwSize) screw.setSize(screwSize)
					if (screw.isScript()) screw.setScript(false)
					if (screw.getFrame() != frame) screw.setFrame(frame)
					if (screw.getLocation().getXml() != target.pose.getXml()) screw.setLocation(target.pose)
				}
				result.add(screw)
			}
			// Remove this pair's previous index-based names after limb reordering;
			for (def stale : holder.getVitamins().findAll { existing -> existing.getName().startsWith(prefix) && !targets.any { target -> target.name == existing.getName() } })
				holder.removeVitamin(stale)
		} finally {
			holder.setPauseEvents(wasPaused)
		}
		return result
	}
}

class PinSideScrew {
	CSG display(CSG cutter) {
		CSG screw = cutter.clone()
		screw.setManipulator(cutter.getManipulator())
		screw.setIsHole(true)
		screw.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(screw, "omit", "pin-side-screw-display")
		screw.getStorage().set("no-physics", true)
		screw.getStorage().set("pin-side-screw-display", true)
		return screw
	}

	VitaminLocation update(def holder, VitaminFrame frame, String name, String screwType, String screwSize,
			TransformNR pose) {
		if (name == null || name.isEmpty())
			throw new IllegalArgumentException("Pin-side screw requires a name")
		boolean wasPaused = holder.isPauseEvents()
		holder.setPauseEvents(true)
		try {
			VitaminLocation screw = holder.getVitamins().find { it.getName() == name }
			if (screw == null) {
				screw = new VitaminLocation(false, name, screwType, screwSize, pose)
				screw.setFrame(frame)
				holder.addVitamin(screw)
			} else {
				if (screw.getType() != screwType) screw.setType(screwType)
				if (screw.getSize() != screwSize) screw.setSize(screwSize)
				if (screw.isScript()) screw.setScript(false)
				if (screw.getFrame() != frame) screw.setFrame(frame)
				if (screw.getLocation().getXml() != pose.getXml()) screw.setLocation(pose)
			}
			return screw
		} finally {
			holder.setPauseEvents(wasPaused)
		}
	}
}

class ServoMountingScrews {
	final NamedVitaminPair vitaminPair = new NamedVitaminPair()
	double dimension(Map configuration, String name) {
		if (!(configuration[name] instanceof Number))
			throw new IllegalArgumentException("Missing numeric vitamin configuration: " + name)
		double value = configuration[name].doubleValue()
		if (!Double.isFinite(value) || value <= 0)
			throw new IllegalArgumentException("Invalid vitamin configuration " + name + "=" + value)
		return value
	}

	List<VitaminLocation> update(def holder, VitaminLocation servo, String limbName, int limbIndex, int linkNumber,
			double servoRotation, String screwType, String screwSize, Map servoDimensions, Map screwDimensions,
			double flangeEdge, double sideClearance, double axisZOffset, double headFaceOffset) {
		if (limbIndex < 0 || linkNumber < 0)
			throw new IllegalArgumentException("Screw naming requires the owning limb index and link number")
		if (![sideClearance, axisZOffset, headFaceOffset].every { Double.isFinite(it) } || sideClearance < 0)
			throw new IllegalArgumentException("Invalid mounting screw placement offsets")
		double headDiameter = dimension(screwDimensions, "headDiameter")
		double headHeight = dimension(screwDimensions, "headHeight")
		double halfSpacing = (dimension(servoDimensions, "servoThinDimentionThickness") + headDiameter) / 2 + sideClearance
		double z = -dimension(servoDimensions, "flangeThickness") / 2 + axisZOffset
		String prefix = "servoMount/" + limbName + "/link-" + linkNumber + "/" + servo.getName() + "/"
		def desired = [-1, 1].collect { side ->
			String name = prefix + "limb-" + limbIndex + (side < 0 ? "/minusY" : "/plusY")
			// Screw shaft points along local -Z; head top is at +headHeight;
			Transform local = new Transform().rotY(-90)
				.move(flangeEdge - headHeight + headFaceOffset, side * halfSpacing, z)
				.rotz(servoRotation - 90)
			Transform pose = TransformFactory.nrToCSG(servo.getLocation()).apply(local)
			[name: name, pose: TransformFactory.csgToNR(pose)]
		}
		List<VitaminLocation> result = vitaminPair.update(holder, servo.getFrame(), screwType, screwSize, prefix, desired)
		Log.debug("Servo mounting screws: " + result.collect { it.getName() } + "; " + screwType + " " + screwSize
			+ "; head face X=" + (flangeEdge + headFaceOffset) + "; Y=+/-" + halfSpacing + "; Z=" + z)
		return result
	}
}

class HornHolderScrews {
	final ServoMountingScrews dimensions
	final NamedVitaminPair vitaminPair = new NamedVitaminPair()

	HornHolderScrews(ServoMountingScrews dimensions) {
		this.dimensions = dimensions
	}

	List<VitaminLocation> update(def holder, VitaminLocation horn, String limbName, int limbIndex, int linkNumber,
			String screwType, String screwSize, Map screwDimensions, double holderRadius, double holderHeight,
			double tipInset, double angleDegrees, Vector3d towardBar, TransformNR hornPose = horn.getLocation()) {
		if (limbIndex < 0 || linkNumber < 0)
			throw new IllegalArgumentException("Horn screw naming requires limb and link indices")
		if (![holderRadius, holderHeight, tipInset, angleDegrees, towardBar.x, towardBar.y, towardBar.z].every { Double.isFinite(it) }
				|| holderRadius <= 0 || holderHeight <= 0 || tipInset < 0 || tipInset >= holderRadius || Math.abs(angleDegrees) >= 90)
			throw new IllegalArgumentException("Invalid horn mounting screw dimensions or angle")
		if (Math.hypot(towardBar.x, towardBar.y) == 0)
			throw new IllegalArgumentException("Cannot aim horn screws when the bar is on the horn axis")
		double boltLength = dimensions.dimension(screwDimensions, "boltLength")
		double tipRadius = holderRadius - tipInset
		double centerZ = holderHeight / 2
		double azimuth = Math.atan2(towardBar.y, towardBar.x)
		String prefix = "hornMount/" + limbName + "/link-" + linkNumber + "/" + horn.getName() + "/"
		def desired = [-1, 1].collect { side ->
			double angle = azimuth + side * Math.toRadians(angleDegrees)
			// Screw tip is at local -boltLength; position it tipInset inside the cylindrical rim;
			Transform local = new Transform().rotY(-90).move(tipRadius + boltLength, 0, centerZ)
				.rotz(-Math.toDegrees(angle))
			Transform pose = TransformFactory.nrToCSG(hornPose).apply(local)
			[name: prefix + "limb-" + limbIndex + (side < 0 ? "/minusAngle" : "/plusAngle"),
			 pose: TransformFactory.csgToNR(pose)]
		}
		// The holder applies the horn pose and inverse DH step in the current-link frame;
		def result = vitaminPair.update(holder, VitaminFrame.LinkOrigin, screwType, screwSize, prefix, desired)
		Log.debug("Horn mounting screws: " + result.collect { it.getName() } + "; " + screwType + " " + screwSize
			+ "; toward-bar degrees=" + Math.toDegrees(azimuth) + "; spread=+/-" + angleDegrees
			+ "; tip inset=" + tipInset + "; tip radius=" + tipRadius + "; holder-local Z=" + centerZ)
		return result
	}
}

class ServoLidFit {
	final SliceProfileExtrusion profileExtrusion = new SliceProfileExtrusion()

	CSG build(CSG uncutLid, double outset,
			Closure slice = { solid, plane, offset, backend -> backend.sliceAtZero(solid, plane, offset) }) {
		return build(uncutLid, outset, uncutLid.getMaxX() - uncutLid.getMinX(), slice)
	}

	CSG build(CSG uncutLid, double outset, double depth,
			Closure slice = { solid, plane, offset, backend -> backend.sliceAtZero(solid, plane, offset) }) {
		if (!Double.isFinite(outset) || outset < 0)
			throw new IllegalArgumentException("Lid fit outset must be finite and nonnegative")
		double bottom = uncutLid.getMinX()
		double top = uncutLid.getMaxX()
		double sourceDepth = top - bottom
		if (!Double.isFinite(sourceDepth) || sourceDepth <= 0)
			throw new IllegalArgumentException("Lid slice source requires a finite positive depth")
		if (!Double.isFinite(depth) || depth <= 0)
			throw new IllegalArgumentException("Lid fit requires a finite positive depth")
		// Sample inside the cap by the kernel's plane tolerance; re-anchor the profile at the exact bottom;
		double sampleX = bottom + Math.min(Plane.getEPSILON(), sourceDepth / 2)
		if (!(sampleX > bottom && sampleX < top))
			throw new IllegalArgumentException("No representable interior plane for lid fit slice")
		Transform plane = new Transform().rotY(-90).movex(bottom)
		Transform samplePlane = new Transform().rotY(-90).movex(sampleX)
		def backend = new CSGManifold3d()
		def profiles = slice(uncutLid, samplePlane, outset, backend)
		if (profiles == null || profiles.isEmpty())
			throw new IllegalArgumentException("Empty lid fit slice: YZ plane at bottom X=" + bottom)
		CSG fit = profileExtrusion.requireGeometry(profileExtrusion.build(profiles, depth, backend).transformed(plane))
		Log.debug("Servo lid fit extents: blank Y=[" + uncutLid.getMinY() + "," + uncutLid.getMaxY()
			+ "]; blank Z=[" + uncutLid.getMinZ() + "," + uncutLid.getMaxZ()
			+ "]; fit Y=[" + fit.getMinY() + "," + fit.getMaxY() + "]; fit Z=[" + fit.getMinZ() + "," + fit.getMaxZ() + "]")
		fit.setIsHole(true)
		fit.getStorage().set("servo-lid-fit", true)
		Log.debug("Servo lid fit: bottom X=" + bottom + "; +X depth=" + depth + "; outset=" + outset
			+ "; contours=" + profiles.size() + "; triangles=" + fit.getTriCount() + "; internal hole")
		return fit
	}
}

class ChamferedBoxGeometry {
	CSG build(double width, double depth, double height, double chamfer) {
		if (![width, depth, height].every { Double.isFinite(it) && it > 0 }
				|| !Double.isFinite(chamfer) || chamfer < 0 || 2 * chamfer >= Math.min(width, Math.min(depth, height)))
			throw new IllegalArgumentException("Invalid chamfered box dimensions or chamfer")
		if (chamfer == 0) return new Cube(width, depth, height).toCSG()
		CSG box = new CSGManifold3d().hull(
			new Cube(width - 2 * chamfer, depth, height - 2 * chamfer).toCSG(),
			new Cube(width, depth - 2 * chamfer, height - 2 * chamfer).toCSG(),
			new Cube(width - 2 * chamfer, depth - 2 * chamfer, height).toCSG())
		if (box == null || box.getTriCount() == 0)
			throw new IllegalStateException("Chamfered box returned no geometry")
		return box
	}
}

class HornHolderBar {
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()

	Map recipe(double side, double thickness, double offsetX, double height, double holderTop, double chamfer, double thetaRadians,
			TransformNR hornPose, TransformNR inverseDh, Affine holderFrame, Color color) {
		if (!Double.isFinite(thickness) || thickness <= 0 || !Double.isFinite(offsetX) || !Double.isFinite(height) || height <= 0 || !Double.isFinite(holderTop) || !Double.isFinite(thetaRadians))
			throw new IllegalArgumentException("Invalid horn-holder bar thickness, offset or height")
		if (holderFrame == null)
			throw new IllegalArgumentException("Link bar requires the horn-holder manipulator")
		CSG source = boxGeometry.build(thickness, side, height, chamfer).toZMax().movez(holderTop)
		// Keep the original ordinal axes separate from the final placement;
		Transform pose = TransformFactory.nrToCSG(inverseDh).apply(TransformFactory.nrToCSG(hornPose))
			.apply(new Transform().rotZ(-Math.toDegrees(thetaRadians))).apply(new Transform().movex(offsetX))
		CSG bar = source.transformed(pose)
		bar.setManipulator(holderFrame)
		bar.setColor(color)
		bar.setIsHole(false)
		bar.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(bar, "identity", "link-bar")
		bar.getStorage().set("servo-link-bar", true)
		return [source: source, pose: pose, frame: holderFrame, solid: bar]
	}

	CSG build(double side, double thickness, double offsetX, double height, double holderTop, double chamfer, double thetaRadians,
			TransformNR hornPose, TransformNR inverseDh, Affine holderFrame, Color color) {
		return recipe(side, thickness, offsetX, height, holderTop, chamfer, thetaRadians, hornPose, inverseDh, holderFrame, color).solid
	}
}

class ScrewAccessPath {
	void validate(Map screw, int faces) {
		for (String key : ["headDiameter", "headHeight", "boltLength"])
			if (!(screw[key] instanceof Number) || !Double.isFinite(screw[key].doubleValue()) || screw[key] <= 0)
				throw new IllegalArgumentException("Invalid screw path dimension: " + key)
		if (faces < 3) throw new IllegalArgumentException("Screw path requires at least three sides")
	}

	CSG build(Map screw, int faces) {
		validate(screw, faces)
		double length = screw.boltLength + screw.headHeight
		CSG path = new Cylinder(screw.headDiameter / 2, screw.headDiameter / 2, length, faces).toCSG()
			.toZMin().movez(screw.headHeight)
		path.setIsHole(true)
		path.getStorage().set("screw-access-path", true)
		return path
	}
}

class SupportPinGeometry {
	CSG build(double radius, double height, double chamfer, int faces) {
		if (![radius, height].every { Double.isFinite(it) && it > 0 } || !Double.isFinite(chamfer)
				|| chamfer < 0 || chamfer >= radius || chamfer >= height || faces < 3)
			throw new IllegalArgumentException("Invalid support pin profile dimensions")
		if (chamfer == 0) return new Cylinder(radius, radius, height, faces).toCSG().toZMin()
		CSG lower = new Cylinder(radius - chamfer, radius, chamfer, faces).toCSG().toZMin()
		CSG upper = new Cylinder(radius, radius, height - chamfer, faces).toCSG().toZMin().movez(chamfer)
		return new CSGManifold3d().union(lower, upper)
	}
}

class PinSideBracket {
	final SupportPinGeometry pinGeometry = new SupportPinGeometry()
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()
	final ServoScrewSupport receiverBuilder = new ServoScrewSupport()

	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Pin-side bracket " + stage + " returned no geometry")
		return shape
	}

	double towardBarDegrees(Map bar, Transform pinPose) {
		CSG source = bar.source
		Vector3d center = new Vector3d((source.getMinX()+source.getMaxX())/2,
			(source.getMinY()+source.getMaxY())/2, (source.getMinZ()+source.getMaxZ())/2)
		Vector3d toward = pinPose.inverse().apply(bar.pose).transform(center)
		if (Math.hypot(toward.x, toward.y) == 0)
			throw new IllegalArgumentException("Cannot align pin bracket to a bar on the pin axis")
		return Math.atan2(toward.y, toward.x)
	}

	Transform screwPlacementTransform(double length, double headDiameter, double headHeight, double angle) {
		if (![length, headDiameter, headHeight].every { Double.isFinite(it) && it > 0 } || !Double.isFinite(angle))
			throw new IllegalArgumentException("Invalid pin-side screw placement dimensions")
		// Vertical screw; head end face flush with the pin-side face and shaft pointing up;
		// its x edge lines up with the rectangle edge near the bar connection, y centered;
		return new Transform().rotY(180).movez(headHeight)
			.move(length - headDiameter / 2, 0, 0).rotz(-Math.toDegrees(angle))
	}

	Map build(Map bar, Transform pinPose, double radius, double height, double margin, double fitOutset,
			double length, double width, double chamfer, int faces, Map screw, double diameterAllowance,
			double coneHeightRadiusRatio, int profileSteps, double opacity) {
		if (bar.frame == null || ![radius, height, length, width].every { Double.isFinite(it) && it > 0 }
				|| ![margin, fitOutset].every { Double.isFinite(it) && it >= 0 })
			throw new IllegalArgumentException("Pin-side bracket requires a frame, positive dimensions and nonnegative radial allowances")
		for (String key : ["headDiameter", "headHeight", "boltLength"])
			if (!(screw[key] instanceof Number) || !Double.isFinite(screw[key].doubleValue()) || screw[key].doubleValue() <= 0)
				throw new IllegalArgumentException("Invalid pin-side screw dimension: " + key)
		if (screw.model == null || screw.model.getTriCount() == 0)
			throw new IllegalArgumentException("Pin-side screw requires a vitamin model")
		if (![diameterAllowance, coneHeightRadiusRatio, opacity].every { Double.isFinite(it) }
				|| diameterAllowance <= 0 || coneHeightRadiusRatio <= 0 || opacity < 0 || opacity > 1 || profileSteps < 2)
			throw new IllegalArgumentException("Invalid pin-side screw receiver parameters")
		double angle = towardBarDegrees(bar, pinPose)
		double bracketHeight = height - 2 * fitOutset
		if (bracketHeight <= 0)
			throw new IllegalArgumentException("Axial pin clearance leaves no bracket height")
		CSG outer = pinGeometry.build(radius + margin, bracketHeight, chamfer, faces).transformed(pinPose)
		CSG rectangle = boxGeometry.build(length, width, bracketHeight, chamfer).toZMin().movex(length / 2)
			.rotz(-Math.toDegrees(angle)).transformed(pinPose).setManipulator(bar.frame)
		CSG keepaway = pinGeometry.build(radius + fitOutset, height, chamfer, faces).transformed(pinPose)
			.setManipulator(bar.frame).setIsHole(true)
		keepaway.getStorage().set("support-pin-clearance", true)
		Transform screwPlacement = screwPlacementTransform(length, screw.headDiameter, screw.headHeight, angle)
		CSG screwSolid = requireGeometry(screw.model.transformed(screwPlacement).transformed(pinPose), "pin-side screw")
			.setManipulator(bar.frame).setIsHole(true)
		screwSolid.getStorage().set("pin-side-screw", true)
		def backend = new CSGManifold3d()
		// The pin-side piece stays a separate part; it is never grouped with the main bracket;
		CSG pinSide = requireGeometry(backend.difference(backend.union(outer, rectangle), keepaway), "pin keepaway subtraction")
		pinSide = requireGeometry(backend.difference(pinSide, screwSolid), "pin-side screw subtraction")
		for (CSG cutter : bar.getOrDefault("cutouts", []))
			pinSide = requireGeometry(backend.difference(pinSide, cutter), "existing horn clearance subtraction")
		pinSide.setManipulator(bar.frame)
		pinSide.setColor(Color.color(0, 1, 0, opacity))
		pinSide.setIsHole(false)
		pinSide.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(pinSide, "identity", "pin-side-bracket")
		pinSide.getStorage().set("pin-side-bracket", true)
		def owner = bar.solid.getStorage().getValue("servo-vitamin-owner")
		if (owner.isPresent()) pinSide.getStorage().set("servo-vitamin-owner", owner.get())
		// The main bracket receives the screw receiver lug, then loses the screw and the pin-side rectangle;
		CSG lug = requireGeometry(receiverBuilder.screwReceiverLug(screw, diameterAllowance, faces,
				coneHeightRadiusRatio, profileSteps, screw.headHeight), "screw receiver lug")
			.transformed(screwPlacement).transformed(pinPose)
		CSG main = requireGeometry(backend.union(bar.solid, lug), "receiver lug union")
		main = requireGeometry(backend.difference(main, screwSolid), "main bracket screw subtraction")
		main = requireGeometry(backend.difference(main, rectangle), "support pin rectangle subtraction")
		for (CSG cutter : bar.getOrDefault("cutouts", []))
			main = requireGeometry(backend.difference(main, cutter), "existing horn clearance subtraction")
		main.setColor(bar.solid.getColor())
		main.setManipulator(bar.frame)
		main.setIsHole(false)
		main.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(main, "identity", "main-bracket")
		main.getStorage().set("servo-link-bar", true)
		if (owner.isPresent()) main.getStorage().set("servo-vitamin-owner", owner.get())
		if (bar.solid.getStorage().getValue("horn-bar-brace").orElse(false)) main.getStorage().set("horn-bar-brace", true)
		Log.debug("Pin-side bracket: radius=" + radius + "; keepaway radius=" + (radius + fitOutset)
			+ "; outer radius=" + (radius + margin) + "; pin height=" + height + "; bracket height=" + bracketHeight
			+ "; outer face flush; inner axial gap=" + (2 * fitOutset) + "; rectangle=[" + length + "," + width + "," + bracketHeight
			+ "]; toward-bar degrees=" + Math.toDegrees(angle)
			+ "; screw head diameter=" + screw.headDiameter + "; screw cut from the pin-side piece and the main bracket"
			+ "; receiver lug added to the main bracket before the screw and rectangle subtraction"
			+ "; pin-side piece separate in transparent green; triangles=" + pinSide.getTriCount())
		return [solid: main, bracket: pinSide, keepaway: keepaway, rectangle: rectangle,
				screwSolid: screwSolid, screwPlacement: screwPlacement]
	}
}

class HornBarBrace {
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()
	final ScrewAccessPath accessPaths = new ScrewAccessPath()

	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Horn bar bracket " + stage + " returned no geometry")
		return shape
	}

	CSG screwLug(Map screw, double allowance, int faces, double chamfer) {
		accessPaths.validate(screw, faces)
		if (!Double.isFinite(allowance) || allowance < 0)
			throw new IllegalArgumentException("Invalid screw lug diameter allowance")
		double radius = (screw.headDiameter + allowance) / 2
		double length = screw.boltLength + screw.headHeight
		return requireGeometry(collar(radius, length, chamfer, faces)
			.movez(screw.headHeight - length).transformed(screw.pose), "screw lug")
	}

	CSG collar(double radius, double height, double chamfer, int faces) {
		if (![radius, height].every { Double.isFinite(it) && it > 0 }
				|| !Double.isFinite(chamfer) || chamfer < 0 || chamfer >= radius || 2 * chamfer >= height || faces < 3)
			throw new IllegalArgumentException("Invalid chamfered horn collar dimensions")
		if (chamfer == 0) return new Cylinder(radius, radius, height, faces).toCSG().toZMin()
		return requireGeometry(new CSGManifold3d().hull(
			new Cylinder(radius - chamfer, radius - chamfer, height, faces).toCSG().toZMin(),
			new Cylinder(radius, radius, height - 2 * chamfer, faces).toCSG().toZMin().movez(chamfer)), "collar")
	}

	Map build(Map bar, Transform holderPose, List screws, double length, double width, double height,
			double holderRadius, double holderMargin, double fitOutset, double diameterAllowance, double chamfer, int faces) {
		if (screws.size() != 2 || bar.frame == null)
			throw new IllegalArgumentException("Horn bracket requires two screws and a bar frame")
		if (![length, width, height, holderRadius].every { Double.isFinite(it) && it > 0 }
				|| ![holderMargin, fitOutset].every { Double.isFinite(it) && it >= 0 })
			throw new IllegalArgumentException("Invalid horn bracket dimensions")
		CSG source = bar.source
		Vector3d center = new Vector3d((source.getMinX()+source.getMaxX())/2,
			(source.getMinY()+source.getMaxY())/2, (source.getMinZ()+source.getMaxZ())/2)
		Vector3d toward = holderPose.inverse().apply(bar.pose).transform(center)
		if (Math.hypot(toward.x, toward.y) == 0)
			throw new IllegalArgumentException("Cannot orient brace toward a bar on the holder axis")
		double angle = Math.atan2(toward.y, toward.x)
		double axialInset = 2 * fitOutset
		double bracketHeight = height - axialInset
		if (bracketHeight <= 0)
			throw new IllegalArgumentException("Axial horn clearance leaves no bracket height")
		CSG rectangle = boxGeometry.build(length, width, bracketHeight, chamfer).toZMin().movez(axialInset).movex(length / 2)
			.rotz(-Math.toDegrees(angle)).transformed(holderPose)
		CSG ringBlank = collar(holderRadius + holderMargin, bracketHeight, chamfer, faces).movez(axialInset).transformed(holderPose)
		List<CSG> lugs = screws.collect { screwLug(it, diameterAllowance, faces, chamfer) }
		CSG lugHull = requireGeometry(new CSGManifold3d().hull(lugs as CSG[]), "chamfered screw lug hull")
		List<CSG> positive = [bar.solid, rectangle, ringBlank, lugHull]
		CSG clearance = new Cylinder(holderRadius + fitOutset, holderRadius + fitOutset, height, faces).toCSG()
			.toZMin().transformed(holderPose).setManipulator(bar.frame).setIsHole(true)
		clearance.getStorage().set("horn-holder-clearance", true)
		List<CSG> cutouts = [clearance]
		for (def screw : screws) {
			cutouts.add(screw.solid)
			CSG path = accessPaths.build(screw, faces).transformed(screw.pose).setManipulator(bar.frame).setIsHole(true)
			path.getStorage().set("screw-access-path", true)
			cutouts.add(path)
		}
		def backend = new CSGManifold3d()
		CSG assembly = requireGeometry(backend.batchUnion(positive as CSG[]), "positive union")
		for (CSG cutter : cutouts)
			assembly = requireGeometry(backend.difference(assembly, cutter), "clearance subtraction")
		assembly.setColor(bar.solid.getColor())
		assembly.setManipulator(bar.frame)
		assembly.setIsHole(false)
		assembly.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(assembly, "identity", "horn-bar-brace")
		assembly.getStorage().set("servo-link-bar", true)
		assembly.getStorage().set("horn-bar-brace", true)
		Log.debug("Horn bar bracket: rectangle=[" + length + "," + width + "," + bracketHeight + "]; holder height=" + height
			+ "; outer/top flush Z=" + height + "; inner axial gap=" + axialInset + "; collar radius="
			+ (holderRadius + holderMargin) + "; clearance radius=" + (holderRadius + fitOutset)
			+ "; lug diameters=" + screws.collect { it.headDiameter + diameterAllowance }
			+ "; lug/path lengths=" + screws.collect { it.boltLength + it.headHeight }
			+ "; lug hull=true; lug chamfer=" + chamfer + "; screw paths=2; toward-bar degrees=" + Math.toDegrees(angle) + "; triangles=" + assembly.getTriCount())
		return [solid: assembly, cutouts: cutouts]
	}
}

class ServoSupportBlock {
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()
	final ServoMountingScrews dimensions

	ServoSupportBlock(ServoMountingScrews dimensions) {
		this.dimensions = dimensions
	}

	CSG build(Map configuration, double clearance, double chamfer, double flangeEdge) {
		if (!Double.isFinite(clearance) || clearance < 0 || !Double.isFinite(chamfer) || chamfer < 0 || !Double.isFinite(flangeEdge))
			throw new IllegalArgumentException("Invalid support block clearance, chamfer or flange edge")
		double width = dimensions.dimension(configuration, "servoThinDimentionThickness") + 2 * clearance
		double depth = dimensions.dimension(configuration, "flangeLongDimention") - chamfer
		double front = flangeEdge - chamfer
		double height = dimensions.dimension(configuration, "servoShaftSideHeight") + clearance
		double top = dimensions.dimension(configuration, "bottomOfFlangeToTopOfBody") - dimensions.dimension(configuration, "flangeThickness")
		CSG block = boxGeometry.build(width, depth, height, chamfer)
		block = block.toZMax().movez(top).movey(front - depth / 2)
		Log.debug("Servo support block: native XYZ dimensions=[" + width + "," + depth + "," + height
			+ "]; top Z=" + top + "; center X=0; front Y=" + front + "; flange end Y=" + flangeEdge + "; chamfer=" + chamfer)
		return block
	}
}

class ServoScrewSupport {
	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Servo screw support " + stage + " returned no geometry")
		return shape
	}

	CSG parabolicCap(double radius, double height, int faces, int profileSteps) {
		if (!Double.isFinite(radius) || radius <= 0 || !Double.isFinite(height) || height <= 0 || faces < 3 || profileSteps < 2)
			throw new IllegalArgumentException("Invalid parabolic cap dimensions or resolution")
		List<Vector3d> points = [new Vector3d(0, 0, -height)]
		for (int step = 1; step <= profileSteps; step++) {
			double fraction = step / (double) profileSteps
			double r = radius * fraction
			// Revolve z = height * ((r/radius)^2 - 1); base at Z=0 and tip toward -Z;
			double z = height * (fraction * fraction - 1)
			for (int side = 0; side < faces; side++) {
				double angle = 2 * Math.PI * side / faces
				points.add(new Vector3d(r * Math.cos(angle), r * Math.sin(angle), z))
			}
		}
		return requireGeometry(new CSGManifold3d().hull(points), "parabolic cap")
	}

	CSG screwReceiverLug(Map screw, double diameterAllowance, int faces, double coneHeightRadiusRatio,
			int profileSteps, double plateThickness) {
		for (String key : ["headDiameter", "headHeight", "boltLength"])
			if (!(screw[key] instanceof Number) || !Double.isFinite(screw[key].doubleValue()) || screw[key].doubleValue() <= 0)
				throw new IllegalArgumentException("Invalid screw receiver lug dimension: " + key)
		if (!Double.isFinite(diameterAllowance) || diameterAllowance <= 0 || faces < 3
				|| !Double.isFinite(coneHeightRadiusRatio) || coneHeightRadiusRatio <= 0 || profileSteps < 2
				|| !Double.isFinite(plateThickness) || plateThickness <= 0 || plateThickness > screw.headHeight.doubleValue())
			throw new IllegalArgumentException("Invalid screw receiver lug parameters")
		double radius = (screw.headDiameter.doubleValue() + diameterAllowance) / 2
		double cylinderLength = screw.boltLength.doubleValue() - plateThickness
		if (cylinderLength <= 0)
			throw new IllegalArgumentException("Screw boltLength must exceed receiver plate thickness: " + screw.boltLength + " <= " + plateThickness)
		double coneHeight = radius * coneHeightRadiusRatio
		// Same construction as the lid screw support: a cylinder around the shaft and a parabolic cap at its far end;
		double plateBottom = screw.headHeight.doubleValue() - plateThickness
		CSG cylinder = new Cylinder(radius, radius, cylinderLength, faces).toCSG().toZMax().movez(plateBottom)
		CSG cap = parabolicCap(radius, coneHeight, faces, profileSteps).movez(plateBottom - cylinderLength)
		return requireGeometry(new CSGManifold3d().hull(cylinder, cap), "screw receiver lug")
	}

	CSG build(CSG servo, List screws, double lidThickness, double diameterAllowance, int faces,
			double coneHeightRadiusRatio, int profileSteps, List<CSG> blocks = [], double opacity = 1, List<CSG> lidKeepaways = []) {
		if (screws.size() != 2 || !Double.isFinite(lidThickness) || lidThickness <= 0
				|| !Double.isFinite(diameterAllowance) || diameterAllowance <= 0
				|| !Double.isFinite(coneHeightRadiusRatio) || coneHeightRadiusRatio <= 0 || faces < 3 || profileSteps < 2)
			throw new IllegalArgumentException("Invalid servo screw support dimensions")
		if (!Double.isFinite(opacity) || opacity < 0 || opacity > 1)
			throw new IllegalArgumentException("Support opacity must be between 0 and 1")
		List<CSG> pieces = []
		def cylinderLengths = []
		def coneHeights = []
		for (def screw : screws) {
			double radius = (screw.headDiameter + diameterAllowance) / 2
			double cylinderLength = screw.boltLength - lidThickness
			if (!Double.isFinite(cylinderLength) || cylinderLength <= 0)
				throw new IllegalArgumentException("Screw boltLength must exceed lid thickness: " + screw.boltLength + " <= " + lidThickness)
			double coneHeight = radius * coneHeightRadiusRatio
			double lidBottom = screw.headHeight - lidThickness
			CSG cylinder = new Cylinder(radius, radius, cylinderLength, faces).toCSG().toZMax().movez(lidBottom)
			CSG cap = parabolicCap(radius, coneHeight, faces, profileSteps).movez(lidBottom - cylinderLength)
			pieces.add(requireGeometry(cylinder.transformed(screw.pose), "cylinder placement"))
			pieces.add(requireGeometry(cap.transformed(screw.pose), "cap placement"))
			cylinderLengths.add(cylinderLength)
			coneHeights.add(coneHeight)
		}
		def backend = new CSGManifold3d()
		CSG support = requireGeometry(backend.hull(pieces as CSG[]), "combined hull")
		for (CSG block : blocks)
			support = requireGeometry(backend.union(support, block), "support block union")
		support = requireGeometry(backend.difference(support, servo), "servo subtraction")
		for (def screw : screws)
			support = requireGeometry(backend.difference(support, screw.solid), "screw subtraction")
		for (CSG keepaway : lidKeepaways)
			support = requireGeometry(backend.difference(support, keepaway), "lid keepaway subtraction")
		support.setColor(Color.color(Color.PURPLE.getRed(), Color.PURPLE.getGreen(), Color.PURPLE.getBlue(), opacity))
		support.setIsHole(false)
		support.getStorage().set("servo-screw-support", true)
		Log.debug("Servo screw support: cylinder lengths=" + cylinderLengths + "; cone heights=" + coneHeights
			+ "; blocks=" + blocks.size() + "; lid keepaways subtracted=" + lidKeepaways.size() + "; opacity=" + opacity + "; triangles=" + support.getTriCount() + "; purple solid; servo and two screws subtracted")
		return support
	}
}

class ServoLidChamfer {
	List<Vector3d> outline(Polygon profile) {
		List<Vector3d> points = new ArrayList<>(profile.getPoints())
		boolean changed = true
		while (changed && points.size() > 3) {
			changed = false
			for (int i = 0; i < points.size(); i++) {
				def a = points[(i + points.size() - 1) % points.size()]
				def b = points[i]
				def c = points[(i + 1) % points.size()]
				double dx = c.x - a.x
				double dy = c.y - a.y
				double span = Math.hypot(dx, dy)
				if (span == 0) continue
				double distance = Math.abs(dx * (b.y - a.y) - dy * (b.x - a.x)) / span
				double projection = (b.x - a.x) * dx + (b.y - a.y) * dy
				// Remove redundant triangulation vertices within the kernel's plane tolerance;
				if (distance <= Plane.getEPSILON() && projection >= 0 && projection <= span * span) {
					points.remove(i)
					changed = true
					break
				}
			}
		}
		return points
	}

	CSG build(CSG lid, double length, int faces) {
		if (!Double.isFinite(length) || length < 0 || faces < 3)
			throw new IllegalArgumentException("Invalid lid chamfer length or resolution")
		if (length == 0) return lid
		double top = lid.getMaxX()
		double depth = top - lid.getMinX()
		if (length >= depth)
			throw new IllegalArgumentException("Lid chamfer must be smaller than lid depth: " + length + " >= " + depth)
		def backend = new CSGManifold3d()
		Transform plane = new Transform().rotY(-90).movex(top)
		double sampleX = top - Math.min(Plane.getEPSILON(), depth / 2)
		if (!(sampleX < top && sampleX > lid.getMinX()))
			throw new IllegalArgumentException("No interior plane for lid chamfer profile")
		def profiles = backend.sliceAtZero(lid, new Transform().rotY(-90).movex(sampleX), 0d)
		List<CSG> cutters = []
		int outerContours = 0
		for (def profile : profiles) {
			def points = outline(profile)
			double area = 0
			for (int i = 0; i < points.size(); i++) {
				def a = points[i]
				def b = points[(i + 1) % points.size()]
				area += a.x * b.y - b.x * a.y
			}
			if (area <= 0) continue
			outerContours++
			for (int i = 0; i < points.size(); i++) {
				def a = points[i]
				def b = points[(i + 1) % points.size()]
				def previous = points[(i + points.size() - 1) % points.size()]
				double dx = b.x - a.x
				double dy = b.y - a.y
				double edgeLength = Math.hypot(dx, dy)
				if (edgeLength == 0)
					throw new IllegalArgumentException("Zero-length lid chamfer contour edge")
				double nx = -dy / edgeLength
				double ny = dx / edgeLength
				// A triangular prism removes equal inset and depth along each outer edge;
				List<Vector3d> wedge = [new Vector3d(a.x, a.y, -length), new Vector3d(b.x, b.y, -length),
					new Vector3d(a.x, a.y, 0), new Vector3d(b.x, b.y, 0),
					new Vector3d(a.x + nx * length, a.y + ny * length, 0),
					new Vector3d(b.x + nx * length, b.y + ny * length, 0)]
				CSG edgeCutter = backend.hull(wedge).transformed(plane)
				if (edgeCutter.getTriCount() == 0)
					throw new IllegalStateException("Empty chamfer edge wedge: " + wedge)
				cutters.add(edgeCutter)
				double turn = (a.x - previous.x) * dy - (a.y - previous.y) * dx
				if (turn < 0) {
					// Conical cutters close the round join at concave corners;
					List<Vector3d> corner = [new Vector3d(a.x, a.y, -length)]
					for (int side = 0; side < faces; side++) {
						double angle = 2 * Math.PI * side / faces
						corner.add(new Vector3d(a.x + length * Math.cos(angle), a.y + length * Math.sin(angle), 0))
					}
					cutters.add(backend.hull(corner).transformed(plane))
				}
			}
		}
		if (cutters.isEmpty())
			throw new IllegalArgumentException("Empty exterior profile for lid top chamfer")
		CSG cutter = backend.batchUnion(cutters as CSG[])
		CSG result = backend.difference(lid, cutter)
		if (result == null || result.getTriCount() == 0)
			throw new IllegalStateException("Lid top chamfer returned no geometry")
		Log.debug("Servo lid chamfer: top X=" + top + "; length=" + length + "; angle=45; exterior contours="
			+ outerContours + "; triangles=" + result.getTriCount())
		return result
	}
}

class ServoLid {
	final ServoLidChamfer chamferBuilder = new ServoLidChamfer()
	final ServoScrewSupport supportBuilder = new ServoScrewSupport()
	final ServoLidFit fitBuilder = new ServoLidFit()
	final ServoInsertionCutter diagnostics

	ServoLid(ServoInsertionCutter diagnostics) {
		this.diagnostics = diagnostics
	}

	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Servo lid " + stage + " returned no geometry")
		return shape
	}

	List<CSG> build(CSG servo, CSG extrusion, double length, List screws, double diameterAllowance, int faces, double fitOutset, double supportConeHeightRadiusRatio = 1, int supportConeProfileSteps = 16, double chamfer = 0, List<CSG> supportBlocks = [], double supportOpacity = 1, Closure depthForFit = { blank -> blank.getMaxX() - blank.getMinX() }) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("Servo lid requires exactly two registered mounting screws")
		if (!Double.isFinite(length) || length <= 0 || !Double.isFinite(diameterAllowance) || diameterAllowance <= 0 || faces < 3)
			throw new IllegalArgumentException("Invalid servo lid cylinder dimensions")
		def cylinders = screws.collect { screw ->
			double radius = (screw.headDiameter + diameterAllowance) / 2
			// The cylinder ends at the screw's head-top plane and extends toward its tip;
			requireGeometry(new Cylinder(radius, radius, length, faces).toCSG().toZMax()
				.movez(screw.headHeight).transformed(screw.pose), "cylinder")
		}
		def backend = new CSGManifold3d()
		CSG bridge = requireGeometry(backend.hull(cylinders as CSG[]), "cylinder hull")
		CSG lid = requireGeometry(backend.union(bridge, extrusion.clone()), "extrusion union")
		List<CSG> fitParts = []
		try {
			CSG extrusionHull = requireGeometry(backend.hull(extrusion.clone()), "fit extrusion hull")
			double fitBottom = bridge.getMinX()
			double stemShift = fitBottom - extrusionHull.getMinX()
			CSG alignedExtrusionHull = requireGeometry(extrusionHull.movex(stemShift), "fit extrusion alignment")
			Log.debug("Servo lid fit alignment: cylinder bottom X=" + fitBottom + "; extrusion shift X=" + stemShift
				+ "; aligned extrusion bottom X=" + alignedExtrusionHull.getMinX())
			CSG fitBlank = requireGeometry(backend.union(bridge, alignedExtrusionHull), "fit blank union")
			Log.debug("Servo lid fit blank: cylinder hull union extrusion hull; triangles=" + fitBlank.getTriCount())
			fitParts.add(fitBuilder.build(fitBlank, fitOutset, depthForFit(fitBlank)))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to create lid fit hole; retaining servo and red lid", error)
		}
		try {
			lid = requireGeometry(chamferBuilder.build(lid, chamfer, faces), "top chamfer")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to chamfer lid top; retaining unchamfered lid", error)
		}
		lid = requireGeometry(backend.difference(lid, servo), "servo subtraction")
		for (def screw : screws)
			lid = requireGeometry(backend.difference(lid, screw.solid), "screw subtraction")
		lid.setIsHole(false)
		lid.setColor(Color.RED)
		lid.getStorage().set("servo-lid", true)
		Log.debug("Servo lid: cylinder diameter=" + (screws[0].headDiameter + diameterAllowance)
			+ "; thickness=" + length + "; triangles=" + lid.getTriCount() + "; red solid; servo and two screws subtracted")
		List<CSG> supportParts = []
		try {
			supportParts.add(supportBuilder.build(servo, screws, length, diameterAllowance, faces,
				supportConeHeightRadiusRatio, supportConeProfileSteps, supportBlocks, supportOpacity, fitParts))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to create screw support; retaining servo, lid and fit hole", error)
		}
		return [lid] + fitParts + supportParts
	}
}

class ServoBodyPinGroup {
	CSG inBodyFrame(CSG body, CSG part) {
		if (!body.hasManipulator() || !part.hasManipulator())
			throw new IllegalArgumentException("Grouped geometry must have manipulators")
		if (body.getManipulator().is(part.getManipulator())) return part
		Transform pose = TransformFactory.affineToCSG(body.getManipulator()).inverse()
			.apply(TransformFactory.affineToCSG(part.getManipulator()))
		return part.transformed(pose)
	}

	CSG build(CSG body, CSG pin, def db, List<CSG> cutouts = [],
			Closure combine = { a, b -> new CSGManifold3d().union(a, b) }) {
		CSG grouped = combine(body, inBodyFrame(body, pin))
		for (CSG cutter : cutouts)
			grouped = new CSGManifold3d().difference(grouped, inBodyFrame(body, cutter))
		if (grouped == null || grouped.getTriCount() == 0)
			throw new IllegalStateException("Body and support pin union returned no geometry")
		grouped.syncProperties(db, body)
		grouped.setManipulator(body.getManipulator())
		grouped.setColor(body.getColor())
		grouped.setIsHole(false)
		grouped.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(grouped, "identity", "body-with-pin")
		grouped.getStorage().set("servo-screw-support", true)
		grouped.getStorage().set("servo-body-with-pin", true)
		return grouped
	}
}

class CsgPropertyCarry {
	static CSG inherit(CSG shape, CSG original) {
		shape.getStorage().syncProperties(original.getStorage())
		if (original.hasManipulator()) shape.setManipulator(original.getManipulator())
		shape.setColor(original.getColor())
		shape.setIsHole(original.isHole())
		shape.setIsWireFrame(original.isWireFrame())
		if (original.hasManufacturing()) shape.setManufacturing(original.getManufacturing())
		return shape
	}
}

class LinkFiducialPin {
	static final String NAME = "linkFiducialPin"
	static final String TYPE = "ElecFreakPin"
	static final String SIZE = "RoundRound"

	Map build(CSG pin, DHParameterKinematics limb, int linkIndex, double footRadius, double footPinRadius) {
		if (pin == null || pin.getTriCount() == 0)
			throw new IllegalArgumentException("Link fiducial requires a " + TYPE + " vitamin model")
		if (![footRadius, footPinRadius].every { Double.isFinite(it) && it > 0 })
			throw new IllegalArgumentException("Invalid foot dimensions for link fiducial pin")
		// Center the pin on its own Z extent before placement;
		pin = pin.movez(-pin.getTotalZ() / 2)
		// Beyond the foot ball, on the foot pin radius, pointing radially out of the foot pin;
		TransformNR offset = new TransformNR(-footRadius - pin.getTotalX() / 2, footPinRadius, 0, new RotationNR(90, 0, 0))
		TransformNR linkFiducial = limb.getLinkConfiguration(linkIndex).getLinkFiducialTransform()
		if (linkFiducial == null)
			throw new IllegalArgumentException("Missing link fiducial transform for link " + linkIndex)
		TransformNR pose = linkFiducial.times(offset)
		// Vitamin placement transforms the raw model, so carry the Z centering in its location;
		TransformNR location = pose.times(new TransformNR(0, 0, -pin.getTotalZ() / 2))
		return [pin: pin, pose: pose, location: location]
	}

	VitaminLocation update(def holder, TransformNR location) {
		boolean wasPaused = holder.isPauseEvents()
		holder.setPauseEvents(true)
		try {
			VitaminLocation vitamin = holder.getVitamins().find { it.getName() == NAME }
			if (vitamin == null) {
				vitamin = new VitaminLocation(false, NAME, TYPE, SIZE, location)
				vitamin.setFrame(VitaminFrame.DefaultFrame)
				holder.addVitamin(vitamin)
			} else {
				if (vitamin.getType() != TYPE) vitamin.setType(TYPE)
				if (vitamin.getSize() != SIZE) vitamin.setSize(SIZE)
				if (vitamin.isScript()) vitamin.setScript(false)
				if (vitamin.getFrame() != VitaminFrame.DefaultFrame) vitamin.setFrame(VitaminFrame.DefaultFrame)
				if (vitamin.getLocation().getXml() != location.getXml()) vitamin.setLocation(location)
			}
			return vitamin
		} finally {
			holder.setPauseEvents(wasPaused)
		}
	}
}

class OrdinalFaceLoft {
	final ServoLidChamfer contourTools = new ServoLidChamfer()
	final SliceProfileExtrusion profileExtrusion = new SliceProfileExtrusion()
	final List<Map> axes = [
		[name: "+X", axis: 0, sign: 1, u: [0d,1d,0d], v: [0d,0d,1d]],
		[name: "-X", axis: 0, sign: -1, u: [0d,1d,0d], v: [0d,0d,-1d]],
		[name: "+Y", axis: 1, sign: 1, u: [0d,0d,1d], v: [1d,0d,0d]],
		[name: "-Y", axis: 1, sign: -1, u: [0d,0d,1d], v: [-1d,0d,0d]],
		[name: "+Z", axis: 2, sign: 1, u: [1d,0d,0d], v: [0d,1d,0d]],
		[name: "-Z", axis: 2, sign: -1, u: [1d,0d,0d], v: [0d,-1d,0d]]]

	Transform inFrame(Map located, Affine destination) {
		if (located.frame == null || destination == null)
			throw new IllegalArgumentException("Loft endpoints require explicit manipulators")
		if (located.frame.is(destination)) return located.pose.copy()
		return TransformFactory.affineToCSG(destination).inverse()
			.apply(TransformFactory.affineToCSG(located.frame)).apply(located.pose)
	}

	Vector3d center(Map located, Affine destination) {
		CSG shape = located.source
		return inFrame(located, destination).transform(new Vector3d(
			(shape.getMinX()+shape.getMaxX())/2, (shape.getMinY()+shape.getMaxY())/2, (shape.getMinZ()+shape.getMaxZ())/2))
	}

	Map ordinal(Map located, String name, Affine destination) {
		def axis = axes.find { it.name == name }
		if (axis == null) throw new IllegalArgumentException("Unknown face ordinal: " + name)
		CSG shape = located.source
		def low = [shape.getMinX(), shape.getMinY(), shape.getMinZ()]
		def high = [shape.getMaxX(), shape.getMaxY(), shape.getMaxZ()]
		def midpoint = (0..2).collect { (low[it] + high[it]) / 2 }
		midpoint[axis.axis] = axis.sign > 0 ? high[axis.axis] : low[axis.axis]
		Vector3d point = new Vector3d(midpoint[0], midpoint[1], midpoint[2])
		Vector3d u = new Vector3d(axis.u[0],axis.u[1],axis.u[2])
		Vector3d v = new Vector3d(axis.v[0],axis.v[1],axis.v[2])
		Vector3d normal = u.cross(v)
		Transform pose = inFrame(located, destination)
		Vector3d placedPoint = pose.transform(point.clone())
		Vector3d placedU = pose.transform(point.plus(u)).minus(placedPoint)
		Vector3d placedV = pose.transform(point.plus(v)).minus(placedPoint)
		return [name: name, point: point, u: u, v: v, normal: normal, pose: pose,
			placedPoint: placedPoint, placedNormal: placedU.cross(placedV).normalized(),
			thickness: high[axis.axis] - low[axis.axis]]
	}

	Map facing(Map located, Vector3d target, Affine destination) {
		if (![target.x, target.y, target.z].every { Double.isFinite(it) })
			throw new IllegalArgumentException("Loft target must be finite")
		def scored = axes.collect { axis ->
			def face = ordinal(located, axis.name, destination)
			Vector3d direction = target.minus(face.placedPoint)
			if (direction.magnitude() <= Plane.getEPSILON())
				throw new IllegalArgumentException("Loft target coincides with face " + axis.name)
			face.score = face.placedNormal.dot(direction.normalized())
			if (!Double.isFinite(face.score)) throw new IllegalArgumentException("Invalid placed normal for face " + axis.name)
			return face
		}
		Map selected = scored.max { it.score }
		if (selected.score <= 0)
			throw new IllegalArgumentException("No ordinal face points toward the loft target")
		Log.debug("Ordinal loft face: selected=" + selected.name + "; scores=" + scored.collectEntries { [(it.name): it.score] })
		return selected
	}

	Transform plane(Map face, Vector3d point) {
		Vector3d u = face.u, v = face.v, n = face.normal
		return new Transform(new Matrix4d([u.x,v.x,n.x,point.x, u.y,v.y,n.y,point.y,
			u.z,v.z,n.z,point.z, 0d,0d,0d,1d] as double[]))
	}

	double sliceInset(Map face, double depth) {
		if (!Double.isFinite(face.thickness) || face.thickness <= 0d)
			throw new IllegalArgumentException("Invalid loft face thickness: " + face.thickness)
		if (!Double.isFinite(depth) || depth < 0d || depth >= face.thickness)
			throw new IllegalArgumentException("Loft slice depth must be in [0, face thickness): " + depth)
		return Math.max(Math.min(Plane.getEPSILON(), face.thickness / 2), depth)
	}

	// Face-local contour at `inset` inside the exterior; plane() maps local +Z to the face normal;
	Polygon localSlice(Map located, Map face, double inset) {
		Vector3d samplePoint = face.point.minus(face.normal.times(inset))
		def profiles = new CSGManifold3d().sliceAtZero(located.source, plane(face, samplePoint), 0d)
		if (profiles == null || profiles.size() != 1)
			throw new IllegalArgumentException("Expected one contour on ordinal face " + face.name + "; got " + (profiles == null ? "null" : profiles.size()))
		return Polygon.fromPoints(contourTools.outline(profiles[0]))
	}

	Polygon slice(Map located, Map face) {
		return slice(located, face, 0d)
	}

	// `depth` 0 returns the exterior section placed on the face; deeper slices sit at their depth;
	Polygon slice(Map located, Map face, double depth) {
		double inset = sliceInset(face, depth)
		Vector3d anchor = depth > 0d ? face.point.minus(face.normal.times(depth)) : face.point
		return localSlice(located, face, inset).transformed(face.pose.copy().apply(plane(face, anchor)))
	}

	// Cut `chamfer` off the face, store the trimmed shape back and return the slice at that depth for the loft;
	Polygon prepare(Map located, Map face, double chamfer) {
		if (!Double.isFinite(chamfer) || chamfer < 0d)
			throw new IllegalArgumentException("Loft chamfer must be finite and nonnegative: " + chamfer)
		if (chamfer == 0d) {
			Polygon profile = slice(located, face, 0d)
			Log.debug("Ordinal loft slice: face=" + face.name + "; chamfer=0; vertices=" + profile.getPoints().size() + "; normal=" + face.placedNormal)
			return profile
		}
		double inset = sliceInset(face, chamfer)
		Polygon contour = localSlice(located, face, inset)
		Transform cutPlane = plane(face, face.point.minus(face.normal.times(chamfer)))
		// Extrude the slice back out along the face normal to cut the exterior cap;
		CSG cutter = profileExtrusion.build([contour], chamfer, new CSGManifold3d()).transformed(cutPlane)
		CSG trimmedSource = new CSGManifold3d().difference(located.source, cutter)
		located.source = CsgPropertyCarry.inherit(trimmedSource, located.source)
		if (located.containsKey("solid")) {
			CSG solid = located.solid
			located.solid = CsgPropertyCarry.inherit(new CSGManifold3d().difference(solid, cutter.transformed(located.pose)), solid)
		}
		Polygon profile = contour.transformed(face.pose.copy().apply(cutPlane))
		Log.debug("Ordinal loft slice: face=" + face.name + "; chamfer=" + chamfer + "; vertices=" + profile.getPoints().size()
			+ "; normal=" + face.placedNormal + "; trimmed triangles=" + located.source.getTriCount())
		return profile
	}

	CSG loft(Polygon first, Polygon second) {
		// Load at the operation boundary so older runtimes retain their original parts on failure;
		Class api = getClass().getClassLoader().loadClass("eu.mihosoft.vrl.v3d.loft.Loft")
		Class modes = getClass().getClassLoader().loadClass('eu.mihosoft.vrl.v3d.loft.Loft$Mode')
		def mode = modes.getEnumConstants().find { it.name() == "OPTIMIZED" }
		if (mode == null) throw new IllegalStateException("Direct profile loft mode is unavailable")
		CSG bridge = api.polygons(first, second, mode)
		if (bridge == null || bridge.getTriCount() == 0)
			throw new IllegalStateException("Face loft returned no geometry")
		Log.debug("Direct two-profile loft: mode=OPTIMIZED; intermediate sections=0; triangles=" + bridge.getTriCount())
		return bridge
	}

	CSG join(CSG destination, Map bar, Polygon first, Polygon second, def db, List<CSG> cutouts = []) {
		def backend = new CSGManifold3d()
		CSG bridge = loft(first, second)
		CSG barInFrame = bar.solid
		if (!bar.frame.is(destination.getManipulator()))
			barInFrame = bar.solid.transformed(TransformFactory.affineToCSG(destination.getManipulator()).inverse()
				.apply(TransformFactory.affineToCSG(bar.frame)))
		CSG joined = backend.batchUnion(destination, barInFrame, bridge)
		List<CSG> allCutouts = new ArrayList<>(cutouts)
		allCutouts.addAll(bar.getOrDefault("cutouts", []))
		for (CSG cutter : allCutouts) {
			Transform pose = destination.getManipulator().is(cutter.getManipulator()) ? new Transform()
				: TransformFactory.affineToCSG(destination.getManipulator()).inverse().apply(TransformFactory.affineToCSG(cutter.getManipulator()))
			joined = backend.difference(joined, cutter.transformed(pose))
		}
		if (joined == null || joined.getTriCount() == 0)
			throw new IllegalStateException("Loft assembly returned no geometry")
		joined.syncProperties(db, destination)
		joined.setManipulator(destination.getManipulator())
		joined.setColor(destination.getColor())
		joined.setIsHole(false)
		joined.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(joined, "identity", "face-loft")
		for (String key : ["servo-screw-support", "servo-body-with-pin", "servo-foot"])
			if (destination.getStorage().getValue(key).orElse(false)) joined.getStorage().set(key, true)
		def owner = destination.getStorage().getValue("servo-vitamin-owner")
		if (owner.isPresent()) joined.getStorage().set("servo-vitamin-owner", owner.get())
		joined.getStorage().set("servo-loft-assembly", true)
		if (bar.solid.getStorage().getValue("horn-bar-brace").orElse(false)) joined.getStorage().set("horn-bar-brace", true)
		if (bar.solid.getStorage().getValue("pin-side-bracket").orElse(false)) joined.getStorage().set("pin-side-bracket", true)
		Log.debug("Ordinal face loft assembly: bridge triangles=" + bridge.getTriCount() + "; final cutouts=" + allCutouts.size() + "; grouped triangles=" + joined.getTriCount())
		return joined
	}
}

class LinkCadCacheRuntime {
	private static final com.google.gson.Gson JSON = new com.google.gson.Gson()
	static final String POLICY = "kinematics-cache-manufacturing"
	static final String ROLE = "kinematics-cache-role"

	static CSG manufacturing(CSG part, String policy, String role) {
		part.getStorage().set(POLICY, policy)
		part.getStorage().set(ROLE, role)
		restoreManufacturing(part)
		return part
	}

	static void restoreManufacturing(CSG part) {
		def policy = part.getStorage().getValue(POLICY).orElse("missing")
		switch (policy) {
			case "identity": part.setManufacturing({ CSG incoming -> incoming }); break
			case "omit": part.setManufacturing({ CSG incoming -> null }); break
			default: throw new IllegalArgumentException("Missing or unsupported cached manufacturing policy: " + policy)
		}
	}

	static void parameterSource(CSG part, VitaminLocation vitamin) {
		part.getStorage().set("kinematics-cache-parameter-source", JSON.toJson([
			name: vitamin.getName(), type: vitamin.getType(), size: vitamin.getSize(), script: vitamin.isScript()]))
	}

	static void restoreParameters(List<CSG> parts, CSGDatabaseInstance db) {
		Map<String, CSG> sources = [:]
		for (CSG part : parts) {
			def source = part.getStorage().getValue("kinematics-cache-parameter-source")
			if (!source.isPresent()) continue
			String json = source.get()
			if (!sources.containsKey(json)) {
				Map record = JSON.fromJson(json, Map)
				VitaminLocation vitamin = new VitaminLocation(record.script, record.name, record.type, record.size, new TransformNR())
				sources[json] = MobileBaseCadManager.vitaminMakeCSG(db, vitamin)
			}
			// Reattach source callbacks without replacing cached geometry, properties or live frames;
			CSG sourcePart = sources[json]
			for (String key : sourcePart.getParameters(db))
				db.setParameter(part, db.get(key), sourcePart.getMapOfparametrics(db).get(key))
			part.setRegenerate(sourcePart.getRegenerate())
		}
	}

	static String filename(String value) {
		return value.replaceAll("[^A-Za-z0-9._-]", "-")
	}

	static void prepare(DHParameterKinematics limb, int index, ArrayList<CSG> parts) {
		Map counts = [:]
		for (CSG part : parts) {
			restoreManufacturing(part)
			String role = part.getStorage().getValue(ROLE).get()
			String owner = part.getStorage().getValue("servo-vitamin-owner")
				.orElse(part.getStorage().getValue("kinematics-cache-vitamin-name").orElse("part"))
			String stem = filename(limb.getScriptingName()) + "-link-" + index + "-" + filename(role) + "-" + filename(owner)
			int occurrence = counts.getOrDefault(stem, 0)
			counts[stem] = occurrence + 1
			part.getStorage().set("kinematics-cache-name", stem + "-" + occurrence)
		}
		// Configuration and preceding-bar generation can update vitamins on other links;
		List records = []
		for (int link = 0; link < limb.getNumberOfLinks(); link++) {
			for (VitaminLocation vitamin : limb.getLinkConfiguration(link).getVitamins()) {
				TransformNR pose = vitamin.getLocation()
				records.add([link: link, name: vitamin.getName(), type: vitamin.getType(), size: vitamin.getSize(),
					script: vitamin.isScript(), frame: vitamin.getFrame().name(),
					position: [pose.getX(), pose.getY(), pose.getZ()],
					quaternion: [pose.getRotation().getRotationMatrix2QuaturnionW(), pose.getRotation().getRotationMatrix2QuaturnionX(),
						pose.getRotation().getRotationMatrix2QuaturnionY(), pose.getRotation().getRotationMatrix2QuaturnionZ()]])
			}
		}
		if (!parts.isEmpty()) parts[0].getStorage().set("kinematics-cache-vitamins", JSON.toJson(records))
	}

	static void restoreVitamins(DHParameterKinematics limb, String json) {
		List records = JSON.fromJson(json, List)
		for (def entry : records.groupBy { it.link }) {
			def holder = limb.getLinkConfiguration(entry.key as int)
			boolean wasPaused = holder.isPauseEvents()
			holder.setPauseEvents(true)
			try {
				for (Map record : entry.value) {
					TransformNR pose = new TransformNR(record.position as double[], record.quaternion as double[])
					VitaminFrame frame = VitaminFrame.valueOf(record.frame)
					VitaminLocation vitamin = holder.getVitamins().find { it.getName() == record.name }
					if (vitamin == null) {
						vitamin = new VitaminLocation(record.script, record.name, record.type, record.size, pose)
						vitamin.setFrame(frame)
						holder.addVitamin(vitamin)
					} else {
						if (vitamin.getType() != record.type) vitamin.setType(record.type)
						if (vitamin.getSize() != record.size) vitamin.setSize(record.size)
						if (vitamin.isScript() != record.script) vitamin.setScript(record.script)
						if (vitamin.getFrame() != frame) vitamin.setFrame(frame)
						if (vitamin.getLocation().getXml() != pose.getXml()) vitamin.setLocation(pose)
					}
				}
			} finally {
				holder.setPauseEvents(wasPaused)
			}
		}
	}
}

class myCadGen implements ICadGenerator, ICachedCadGenerator{
	String linkServoVitaminType = "hobbyServo"
	String linkServoVitaminSize = "mg92b"
	String linkShaftVitaminType = "hobbyServoHorn"
	String linkShaftVitaminSize = "standardMicro2"


	final ServoInsertionCutter servoCutter = new ServoInsertionCutter()
	final ServoMountingScrews servoMountingScrews = new ServoMountingScrews()
	final HornHolderScrews hornHolderScrews = new HornHolderScrews(servoMountingScrews)
	final HornBarBrace hornBarBrace = new HornBarBrace()
	final SupportPinGeometry supportPinGeometry = new SupportPinGeometry()
	final PinSideBracket pinSideBracket = new PinSideBracket()
	final PinSideScrew pinSideScrew = new PinSideScrew()
	final ScrewAccessPath screwAccessPath = new ScrewAccessPath()
	double hornScrewAngleDegrees = 23
	double hornScrewTipInset = 4
	final ServoSupportBlock supportBlock = new ServoSupportBlock(servoMountingScrews)
	double supportOpacity = 0.5
	final ServoLid servoLid = new ServoLid(servoCutter)
	final ServoBodyPinGroup bodyPinGroup = new ServoBodyPinGroup()
	final HornHolderBar linkBarBuilder = new HornHolderBar()
	final OrdinalFaceLoft faceLoft = new OrdinalFaceLoft()
	final LinkFiducialPin linkFiducialPin = new LinkFiducialPin()
	double footPinLength = 15
	double footPinRadius = 5
	double footRadius = 7.5
	double linkBarSize = 10
	double linkBarThickness = 5
	double linkBarOffsetX = 21
	// Extend both bracket rectangles this much past the bar axis so they overlap the bar by at least the chamfer length
	double bracketRectangleExtension = 1
	double lastLinkBarRotationDegrees = 35
	double lidFitOutset = 0.1
	double supportConeHeightRadiusRatio = 1.0
	int supportConeProfileSteps = 16
	double lidCylinderDiameterAllowance = 0.2
	String mountingScrewVitaminType = "chamferedScrew"
	String mountingScrewVitaminSize = "Num4_HalfInch_12"
	String mountingScrewDiameterOffsetParameter = "printerOffset"
	double mountingScrewSideClearance = 1.0
	double mountingScrewAxisZOffset = 0
	double mountingScrewHeadFaceOffset = 0
	double chamfer = 1
	double loftChamferOffset = 0.1
	final double SERVOhORNCIRCLERad = 12
	final double SERVOhORNCIRCLERHeight = 9
	final double SupportPinDistanceFromBottom = 2
	final double SupportPinDiameter = 10
	final double SupportPinHeight = 5
	final int NumberOfFaces = 64
	CSG mountKeepaway = new Cylinder(SERVOhORNCIRCLERad-2,SERVOhORNCIRCLERad-2, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
	
	eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance csgdb;
	public myCadGen(eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance db) {
		csgdb=db;
	}
	private ArrayList<CSG> placedVitamins(def vitamins, Affine manipulator, TransformNR offset = new TransformNR(), boolean wireFrame = true, double servoRotation = 90, Map mountingScrewPairs = [:],
			Closure barHeightFor = { vitamin -> linkBarHeight(Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())) }) {
		ArrayList<CSG> placedParts = []
		Map screwOwners = [:]
		mountingScrewPairs.each { owner, screws -> screws.each { screw -> screwOwners[screw.getName()] = owner } }
		// Bake poses into geometry; CaDoodle creates fresh meshes without mesh-only offsets;
		// Pin-side screws are emitted with their bracket from the actual hole cutter;
		for (def vitamin : vitamins.findAll { !it.getName().startsWith("pinSideScrew/") && (wireFrame || it.getType() != "hobbyServo") }) {
			try {
				CSG origin = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
				boolean isServo = vitamin.getType() == "hobbyServo"
				def parts = isServo ? servoCutter.build(origin.rotz(90), {
					servoCutter.mountingFlangeEdge(Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize()))
				}) : [origin]
				if (isServo && parts.size() == 2) {
					try {
						def lidParts = buildServoLid(vitamin, servoRotation, parts[0], parts[1], mountingScrewPairs.get(vitamin.getName(), []), { -> barHeightFor(vitamin) })
						parts = [parts[0]] + lidParts
					} catch (VirtualMachineError | ThreadDeath fatal) {
						throw fatal
					} catch (Throwable error) {
						servoCutter.reportFailure("Failed to build servo lid; retaining servo hole geometry", error)
						parts = [parts[0]]
					}
				}
				for (int partIndex = 0; partIndex < parts.size(); partIndex++) {
					CSG part = parts[partIndex]
					boolean isLid = part.getStorage().getValue("servo-lid").orElse(false)
					boolean isFitHole = part.getStorage().getValue("servo-lid-fit").orElse(false)
					boolean isSupport = part.getStorage().getValue("servo-screw-support").orElse(false)
					boolean fullHorn = vitamin.getType() == linkShaftVitaminType
					appendGeometry(placedParts, "vitamin " + vitamin.getType()) {
						CSG local = isServo ? part.rotz(servoRotation-90) : part
						CSG placed = local.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
							.transformed(TransformFactory.nrToCSG(offset))
						placed.syncProperties(csgdb, origin)
						LinkCadCacheRuntime.parameterSource(placed, vitamin)
						placed.getStorage().set("kinematics-cache-vitamin-name", vitamin.getName())
						if (isLid || isSupport)
							PrintedPartPhysicalMetadata.clearInheritedMass(placed)
						if (isServo)
							placed.setIsHole(!(isLid || isSupport))
						if (isLid) {
							placed.setColor(Color.RED)
							placed.getStorage().set("servo-lid", true)
							LinkCadCacheRuntime.manufacturing(placed, "identity", "servo-lid")
						}
						if (isFitHole) {
							placed.getStorage().set("servo-lid-fit", true)
							placed.getStorage().set("servo-vitamin-owner", vitamin.getName())
							LinkCadCacheRuntime.manufacturing(placed, "identity", "servo-lid-fit")
						}
						if (isSupport) {
							placed.setColor(part.getColor())
							placed.getStorage().set("servo-screw-support", true)
							placed.getStorage().set("servo-vitamin-owner", vitamin.getName())
							LinkCadCacheRuntime.manufacturing(placed, "identity", "servo-support")
						}
						if (fullHorn)
							placed.getStorage().set("full-horn-display", true)
						if (isServo && partIndex == 0) {
							placed.getStorage().set("servo-cutout", true)
							placed.getStorage().set("servo-vitamin-owner", vitamin.getName())
						}
						if (wireFrame && screwOwners.containsKey(vitamin.getName())) {
							placed.getStorage().set("servo-screw-cutout", true)
							placed.getStorage().set("servo-vitamin-owner", screwOwners[vitamin.getName()])
						}
						placed.setIsWireFrame(isServo ? false : wireFrame)
						placed.setManipulator(manipulator)
						return placed
					}
				}
				if (wireFrame && screwOwners.containsKey(vitamin.getName())) {
					appendGeometry(placedParts, "screw access path " + vitamin.getName()) {
						Map dimensions = screwGeometryDimensions(vitamin, origin)
						CSG path = screwAccessPath.build(dimensions, NumberOfFaces)
							.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
							.transformed(TransformFactory.nrToCSG(offset))
						path.setManipulator(manipulator)
						path.setIsHole(true)
						path.getStorage().set("screw-access-path", true)
						path.getStorage().set("servo-vitamin-owner", screwOwners[vitamin.getName()])
						Log.debug("Screw access path: " + vitamin.getName() + "; diameter=" + dimensions.headDiameter
							+ "; length=" + (dimensions.boltLength + dimensions.headHeight) + "; outward from head; internal cutter")
						return path
					}
				}
			} catch (VirtualMachineError | ThreadDeath fatal) {
				throw fatal
			} catch (Throwable error) {
				servoCutter.reportFailure("Failed to load vitamin " + vitamin.getType() + "; retaining previously generated geometry", error)
			}
		}
		return placedParts
	}
	double screwHeadDiameter(Map dimensions, CSG screw) {
		double nominal = servoMountingScrews.dimension(dimensions, "headDiameter")
		double offset = 0
		if (screw.getParameters(csgdb).contains(mountingScrewDiameterOffsetParameter)) {
			def parameter = csgdb.get(mountingScrewDiameterOffsetParameter)
			if (parameter == null)
				throw new IllegalArgumentException("Missing screw vitamin parameter " + mountingScrewDiameterOffsetParameter)
			offset = parameter.getMM()
			if (!Double.isFinite(offset) || offset < 0)
				throw new IllegalArgumentException("Invalid screw vitamin diameter offset: " + offset)
		}
		Log.debug("Servo lid screw head: configuration diameter=" + nominal + "; " + mountingScrewDiameterOffsetParameter
			+ "=" + offset + "; effective diameter=" + (nominal + offset) + "; cylinder diameter=" + (nominal + offset + lidCylinderDiameterAllowance))
		return nominal + offset
	}

	private Map screwGeometryDimensions(VitaminLocation vitamin, CSG model) {
		Map dimensions = Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())
		return [headDiameter: screwHeadDiameter(dimensions, model),
			headHeight: servoMountingScrews.dimension(dimensions, "headHeight"),
			boltLength: servoMountingScrews.dimension(dimensions, "boltLength")]
	}

	private List<CSG> buildServoLid(def vitamin, double servoRotation, CSG servo, CSG extrusion, List<VitaminLocation> screws, Closure barHeight) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("No complete mounting screw pair for " + vitamin.getName())
		Transform toSliceFrame = new Transform().rotZ(90 - servoRotation)
			.apply(TransformFactory.nrToCSG(vitamin.getLocation()).inverse())
		def screwGeometry = screws.collect { screw ->
			Map dimensions = Vitamins.getConfiguration(screw.getType(), screw.getSize())
			Transform pose = toSliceFrame.copy().apply(TransformFactory.nrToCSG(screw.getLocation()))
			CSG screwModel = MobileBaseCadManager.vitaminMakeCSG(csgdb, screw)
			[headDiameter: screwHeadDiameter(dimensions, screwModel),
			 headHeight: servoMountingScrews.dimension(dimensions, "headHeight"),
			 boltLength: servoMountingScrews.dimension(dimensions, "boltLength"), pose: pose,
			 solid: screwModel.transformed(pose)]
		}
		Map servoDimensions = Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())
		double flangeLength = servoMountingScrews.dimension(servoDimensions, "flangeLongDimention")
		double bodyLength = servoMountingScrews.dimension(servoDimensions, "servoThickDimentionThickness")
		double cylinderHeight = (flangeLength - bodyLength) / 2
		List<CSG> supportBlocks = []
		try {
			supportBlocks.add(supportBlock.build(servoDimensions, SupportPinDistanceFromBottom, chamfer,
				servoCutter.mountingFlangeEdge(servoDimensions)).rotz(90))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to build servo support block; retaining cones, lid and fit hole", error)
		}
		return servoLid.build(servo, extrusion, cylinderHeight, screwGeometry, lidCylinderDiameterAllowance, NumberOfFaces, lidFitOutset,
			supportConeHeightRadiusRatio, supportConeProfileSteps, chamfer, supportBlocks, supportOpacity, { blank -> barHeight() })
	}

	private ArrayList<CSG> outputParts(ArrayList<CSG> parts) {
		// The full horn is replaced by the trunked horn hole; keepaways and screw paths remain internal cutters;
		ArrayList<CSG> output = parts.findAll { !it.getStorage().getValue("servo-lid-fit").orElse(false)
			&& !it.getStorage().getValue("screw-access-path").orElse(false)
			&& !it.getStorage().getValue("full-horn-display").orElse(false) }
		Log.debug("Servo CAD output: omitted " + parts.count { it.getStorage().getValue("servo-lid-fit").orElse(false) }
			+ " lid keepaways, " + parts.count { it.getStorage().getValue("screw-access-path").orElse(false) }
			+ " screw paths and " + parts.count { it.getStorage().getValue("full-horn-display").orElse(false) }
			+ " full horns; returning " + output.size() + " objects")
		return output
	}

	private boolean isServoGeneratedPart(CSG part) {
		return part.getStorage().getValue("servo-lid").orElse(false)
			|| part.getStorage().getValue("servo-lid-fit").orElse(false)
			|| part.getStorage().getValue("servo-screw-support").orElse(false)
	}

	private void appendGeometry(ArrayList<CSG> back, String stage, Closure generate) {
		try {
			CSG shape = generate()
			if (shape == null || shape.getTriCount() == 0)
				throw new IllegalStateException(stage + " returned no geometry")
			back.add(shape)
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to generate " + stage + "; retaining previously generated geometry", error)
		}
	}
	private CSG hornMount(def hornVitamin, TransformNR offset, Affine manipulator) {
		CSG horn = MobileBaseCadManager.vitaminMakeCSG(csgdb, hornVitamin)
		CSG mount = new Cylinder(SERVOhORNCIRCLERad,SERVOhORNCIRCLERad, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
			.difference(horn.intersect(mountKeepaway))
			.transformed(TransformFactory.nrToCSG(hornVitamin.getLocation()))
			.transformed(TransformFactory.nrToCSG(offset))
		mount.setManipulator(manipulator)
		LinkCadCacheRuntime.manufacturing(mount, "identity", "horn-mount")
		return mount
	}
	private CSG hornTrunkCutout(def hornVitamin, TransformNR offset, Affine manipulator) {
		CSG horn = MobileBaseCadManager.vitaminMakeCSG(csgdb, hornVitamin)
		CSG trunked = horn.intersect(mountKeepaway)
			.transformed(TransformFactory.nrToCSG(hornVitamin.getLocation()))
			.transformed(TransformFactory.nrToCSG(offset))
		trunked.setManipulator(manipulator)
		trunked.setIsHole(true)
		trunked.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(trunked, "identity", "horn-trunk")
		trunked.getStorage().set("horn-trunk-cutout", true)
		Log.debug("Horn trunk cutout: the trunked horn used to cut the mount hole is output as a hole; triangles=" + trunked.getTriCount())
		return trunked
	}
	private void appendBodyWithPin(ArrayList<CSG> parts, String owner, double halfHeight, Affine manipulator) {
		ArrayList<CSG> pins = []
		appendGeometry(pins, "support pin") { supportPin(halfHeight, manipulator) }
		if (pins.isEmpty()) return
		CSG pin = pins[0]
		try {
			def bodies = parts.findAll { part ->
				part.getStorage().getValue("servo-screw-support").orElse(false)
					&& part.getStorage().getValue("servo-vitamin-owner").filter { it == owner }.isPresent()
			}
			if (bodies.size() != 1)
				throw new IllegalStateException("Expected one body for servo " + owner + ", found " + bodies.size())
			CSG body = bodies[0]
			def cutouts = assemblyCutters(parts, owner)
			CSG grouped = bodyPinGroup.build(body, pin, csgdb, cutouts)
			grouped.getStorage().set("servo-vitamin-owner", owner)
			parts.set(parts.indexOf(body), grouped)
			Log.debug("Servo body/support pin: " + owner + "; triangles=" + grouped.getTriCount() + "; one solid in body frame")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to group body and support pin; retaining separate geometry", error)
			parts.add(pin)
		}
	}

	private CSG supportPin(double servoHalfHeight, Affine manipulator) {
		double radius = SupportPinDiameter / 2
		double gapRadius = (SupportPinDiameter + 5) / 2

		CSG pin = supportPinGeometry.build(radius, SupportPinHeight, chamfer, NumberOfFaces)
			.union(new Cylinder(gapRadius, gapRadius, SupportPinDistanceFromBottom, NumberOfFaces).toCSG().toZMin().movez(SupportPinHeight))
			.movez(-servoHalfHeight-SupportPinDistanceFromBottom-SupportPinHeight)
		pin.setManipulator(manipulator)
		LinkCadCacheRuntime.manufacturing(pin, "identity", "support-pin")
		return pin
	}
	private void appendPinSidePiece(ArrayList<CSG> parts, Map bar, CSG piece = bar.pinBracket) {
		if (piece == null) return
		parts.add(piece)
		parts.add(pinSideScrew.display(bar.pinScrewCutter))
	}

	private CSG detachPinSidePiece(Map bar, List<CSG> cutters) {
		CSG piece = bar.pinBracket
		if (piece == null) return null
		Color color = piece.getColor()
		def owner = piece.getStorage().getValue("servo-vitamin-owner")
		def backend = new CSGManifold3d()
		for (CSG cutter : cutters) {
			Transform pose = piece.getManipulator().is(cutter.getManipulator()) ? new Transform()
				: TransformFactory.affineToCSG(piece.getManipulator()).inverse().apply(TransformFactory.affineToCSG(cutter.getManipulator()))
			CSG next = backend.difference(piece, cutter.transformed(pose))
			if (next == null || next.getTriCount() == 0)
				throw new IllegalStateException("Pin-side piece cutter subtraction returned no geometry")
			piece = CsgPropertyCarry.inherit(next, piece)
		}
		piece.setManipulator(bar.frame)
		piece.setColor(color)
		piece.setIsHole(false)
		piece.setIsWireFrame(false)
		LinkCadCacheRuntime.manufacturing(piece, "identity", "pin-side-bracket")
		piece.getStorage().set("pin-side-bracket", true)
		if (owner.isPresent()) piece.getStorage().set("servo-vitamin-owner", owner.get())
		return piece
	}

	private Map footRecipe(Affine manipulator) {
		if (![footPinLength, footPinRadius, footRadius].every { Double.isFinite(it) && it > 0 })
			throw new IllegalArgumentException("Foot and pin dimensions must be finite and positive")
		CSG pin = new Cylinder(footPinRadius, footPinRadius, footPinLength, NumberOfFaces).toCSG().toZMin()
		Transform pose = new Transform().rotY(90)
		CSG foot = new CSGManifold3d().union(new Sphere(footRadius).toCSG(), pin.transformed(pose))
		foot.setManipulator(manipulator)
		LinkCadCacheRuntime.manufacturing(foot, "identity", "foot")
		foot.getStorage().set("servo-foot", true)
		Log.debug("Servo foot pin: length=" + footPinLength + "; radius=" + footPinRadius + "; original +Z cap points along foot-local -X")
		return [source: pin, pose: pose, frame: manipulator, solid: foot]
	}

	private double linkBarHeight(Map dimensions) {
		return (servoMountingScrews.dimension(dimensions, "servoShaftSideHeight")
			+ SupportPinDistanceFromBottom + SupportPinHeight + SERVOhORNCIRCLERHeight)
	}

	private List<CSG> assemblyCutters(List<CSG> parts, String owner) {
		def cutters = parts.findAll { part ->
			part.getStorage().getValue("servo-vitamin-owner").filter { value -> value == owner }.isPresent()
				&& (part.getStorage().getValue("servo-lid-fit").orElse(false)
					|| part.getStorage().getValue("servo-cutout").orElse(false)
					|| part.getStorage().getValue("servo-screw-cutout").orElse(false)
					|| part.getStorage().getValue("screw-access-path").orElse(false))
		}
		Log.debug("Servo assembly cutouts: owner=" + owner + "; lid=" + cutters.count { it.getStorage().getValue("servo-lid-fit").orElse(false) }
			+ "; servo=" + cutters.count { it.getStorage().getValue("servo-cutout").orElse(false) }
			+ "; screws=" + cutters.count { it.getStorage().getValue("servo-screw-cutout").orElse(false) }
			+ "; paths=" + cutters.count { it.getStorage().getValue("screw-access-path").orElse(false) })
		return cutters
	}

	private double barRotation(DHParameterKinematics limb, int index) {
		double theta = limb.getChain().getLinks().get(index).getTheta()
		double adjustment = index == limb.getNumberOfLinks() - 1 ? lastLinkBarRotationDegrees : 0
		return theta - Math.toRadians(adjustment)
	}

	private Map barRecipe(DHParameterKinematics limb, int index) {
		def configuration = limb.getLinkConfiguration(index)
		Map dimensions = Vitamins.getConfiguration(configuration.getElectroMechanicalType(), configuration.getElectroMechanicalSize())
		double halfHeight = servoMountingScrews.dimension(dimensions, "servoShaftSideHeight") / 2
		double height = linkBarHeight(dimensions)
		TransformNR hornPose = configuration.getShaftVitamin().getLocation().copy()
		hornPose.setZ(halfHeight)
		Map bar = linkBarBuilder.recipe(linkBarSize, linkBarThickness, linkBarOffsetX, height, SERVOhORNCIRCLERHeight, chamfer,
			barRotation(limb, index), hornPose, limb.getDHStep(index).inverse(), limb.getListener(index),
			Color.color(Color.PURPLE.getRed(), Color.PURPLE.getGreen(), Color.PURPLE.getBlue(), supportOpacity))
		bar.solid.getStorage().set("servo-vitamin-owner", configuration.getElectroMechanicalVitamin().getName())
		try {
			def pairs = registerHornMountingScrews(limb, index)
			def hornScrews = pairs.get(configuration.getShaftVitamin().getName(), [])
			if (hornScrews.size() != 2) throw new IllegalStateException("Missing horn screw pair for bar bracket")
			Transform inverseDh = TransformFactory.nrToCSG(limb.getDHStep(index).inverse())
			Transform holderPose = inverseDh.copy().apply(TransformFactory.nrToCSG(hornPose))
			def screws = hornScrews.collect { vitamin ->
				CSG model = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
				Map screw = screwGeometryDimensions(vitamin, model)
				screw.pose = inverseDh.copy().apply(TransformFactory.nrToCSG(vitamin.getLocation()))
				screw.solid = model.transformed(screw.pose).setManipulator(bar.frame).setIsHole(true)
				return screw
			}
			Map bracket = hornBarBrace.build(bar, holderPose, screws, Math.abs(linkBarOffsetX) + bracketRectangleExtension, linkBarSize, SERVOhORNCIRCLERHeight,
				SERVOhORNCIRCLERad, SupportPinDistanceFromBottom, lidFitOutset, lidCylinderDiameterAllowance, chamfer, NumberOfFaces)
			bracket.solid.getStorage().set("servo-vitamin-owner", configuration.getElectroMechanicalVitamin().getName())
			bar.solid = bracket.solid
			bar.cutouts = bracket.cutouts
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to build horn bracket for link " + index + "; retaining plain bar", error)
		}
		try {
			Affine pinFrame = index == 0 ? limb.getRootListener() : limb.getListener(index - 1)
			if (pinFrame == null) throw new IllegalArgumentException("Support pin has no previous-link frame")
			double bottom = -halfHeight - SupportPinDistanceFromBottom - SupportPinHeight
			Transform pinPose = TransformFactory.affineToCSG(bar.frame).inverse()
				.apply(TransformFactory.affineToCSG(pinFrame)).apply(new Transform().movez(bottom))
			String owner = configuration.getElectroMechanicalVitamin().getName()
			// Register the pin-side screw vitamin; the pose is refined once the bracket placement is known;
			Map screwConfig = Vitamins.getConfiguration(mountingScrewVitaminType, mountingScrewVitaminSize)
			double angle = pinSideBracket.towardBarDegrees(bar, pinPose)
			Transform initialPlacement = pinSideBracket.screwPlacementTransform(Math.abs(linkBarOffsetX) + bracketRectangleExtension,
				servoMountingScrews.dimension(screwConfig, "headDiameter"),
				servoMountingScrews.dimension(screwConfig, "headHeight"), angle)
			def screwVitamin = pinSideScrew.update(configuration, VitaminFrame.DefaultFrame,
				"pinSideScrew/" + limb.getScriptingName() + "/link-" + index + "/" + owner,
				mountingScrewVitaminType, mountingScrewVitaminSize,
				TransformFactory.csgToNR(pinPose.copy().apply(initialPlacement)))
			CSG screwModel = MobileBaseCadManager.vitaminMakeCSG(csgdb, screwVitamin)
			Map screwSpec = screwGeometryDimensions(screwVitamin, screwModel)
			screwSpec.model = screwModel
			Map bracket = pinSideBracket.build(bar, pinPose, SupportPinDiameter / 2, SupportPinHeight,
				SupportPinDistanceFromBottom, lidFitOutset, Math.abs(linkBarOffsetX) + bracketRectangleExtension, linkBarSize, chamfer, NumberOfFaces,
				screwSpec, lidCylinderDiameterAllowance, supportConeHeightRadiusRatio, supportConeProfileSteps, supportOpacity)
			// Match the green bracket's current-link frame and the transform used by its screw cutter;
			screwVitamin.setLocation(TransformFactory.csgToNR(pinPose.copy().apply(bracket.screwPlacement)))
			// Rectangle and screw remain cutters so downstream grouping keeps the pin-side separation;
			bar.cutouts = (bar.cutouts ?: []) + [bracket.rectangle, bracket.screwSolid]
			bar.solid = bracket.solid
			bar.pinBracket = bracket.bracket
			bar.pinScrewCutter = bracket.screwSolid
			bar.pinKeepaway = bracket.keepaway
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to build pin-side bracket for link " + index + "; retaining existing bar geometry", error)
		}
		return bar
	}

	private Map boxRecipe(DHParameterKinematics limb, int index, CSG body) {
		def vitamin = limb.getLinkConfiguration(index).getElectroMechanicalVitamin()
		Map dimensions = Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())
		CSG source = supportBlock.build(dimensions, SupportPinDistanceFromBottom, chamfer, servoCutter.mountingFlangeEdge(dimensions))
		Transform prefix = vitamin.getFrame() == VitaminFrame.LinkOrigin
			? TransformFactory.nrToCSG(limb.getDHStep(index).inverse()) : new Transform()
		Transform pose = prefix.apply(TransformFactory.nrToCSG(vitamin.getLocation()))
			.apply(new Transform().rotZ(index == 1 ? 180 : 90))
		return [source: source, pose: pose, frame: body.getManipulator(), solid: body]
	}

	private void connectPreviousBar(ArrayList<CSG> parts, DHParameterKinematics limb, int index) {
		if (index == 0) return
		List<Map> bars = []
		try {
			Map bar = barRecipe(limb, index - 1)
			bars.add(bar)
			String owner = limb.getLinkConfiguration(index).getElectroMechanicalVitamin().getName()
			def bodies = parts.findAll { it.getStorage().getValue("servo-screw-support").orElse(false)
				&& it.getStorage().getValue("servo-vitamin-owner").filter { value -> value == owner }.isPresent() }
			if (bodies.size() != 1) throw new IllegalStateException("Expected one body for preceding-bar loft, got " + bodies.size())
			CSG body = bodies[0]
			Map box = boxRecipe(limb, index, body)
			Affine frame = body.getManipulator()
			Map barFace = faceLoft.facing(bar, faceLoft.center(box, frame), frame)
			Map boxFace = faceLoft.facing(box, faceLoft.center(bar, frame), frame)
			def cutouts = assemblyCutters(parts, owner)
			Polygon barProfile = faceLoft.prepare(bar, barFace, chamfer + loftChamferOffset)
			Polygon boxProfile = faceLoft.prepare(box, boxFace, chamfer + loftChamferOffset)
			CSG joined = faceLoft.join(box.solid, bar, barProfile, boxProfile, csgdb, cutouts)
			joined.getStorage().set("servo-body-bar-loft", true)
			parts.set(parts.indexOf(body), joined)
			CSG pinPiece = detachPinSidePiece(bar, cutouts)
			if (pinPiece != null) {
				appendPinSidePiece(parts, bar, pinPiece)
				Log.debug("Pin-side piece: returned separately from the main bracket; triangles=" + pinPiece.getTriCount())
			}
			Log.debug("Servo body loft: link=" + index + "; preceding bar=" + (index-1) + "; bar face=" + barFace.name
				+ "; box face=" + boxFace.name + "; previous-link frame; one grouped part")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed body/preceding-bar loft for link " + index + "; retaining body and bar separately", error)
			for (Map bar : bars) {
				parts.add(bar.solid)
				appendPinSidePiece(parts, bar)
			}
		}
	}

	private Map linkFiducialPinModel(DHParameterKinematics limb, int index) {
		VitaminLocation raw = new VitaminLocation(false, LinkFiducialPin.NAME, LinkFiducialPin.TYPE, LinkFiducialPin.SIZE, new TransformNR())
		raw.setFrame(VitaminFrame.DefaultFrame)
		CSG model = MobileBaseCadManager.vitaminMakeCSG(csgdb, raw)
		return linkFiducialPin.build(model, limb, index, footRadius, footPinRadius)
	}

	private void registerLinkFiducialPin(DHParameterKinematics limb, int index) {
		try {
			Map pin = linkFiducialPinModel(limb, index)
			linkFiducialPin.update(limb.getLinkConfiguration(index), pin.location)
			Log.debug("Link fiducial pin: link=" + index + "; type=" + LinkFiducialPin.TYPE + "/" + LinkFiducialPin.SIZE
				+ "; pose=" + pin.location.toSimpleString() + "; registered on the link vitamins")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to register link fiducial pin for link " + index, error)
		}
	}

	private void connectFoot(ArrayList<CSG> parts, DHParameterKinematics limb, int index) {
		Map endpoints = [:]
		for (def endpoint : [[name: "foot", build: { footRecipe(limb.getListener(index)) }],
				[name: "bar", build: { barRecipe(limb, index) }]]) {
			try {
				endpoints[endpoint.name] = endpoint.build()
			} catch (VirtualMachineError | ThreadDeath fatal) {
				throw fatal
			} catch (Throwable error) {
				servoCutter.reportFailure("Failed to build final-link " + endpoint.name + "; retaining other endpoint geometry", error)
			}
		}
		if (endpoints.size() != 2) {
			for (Map endpoint : endpoints.values()) {
				parts.add(endpoint.solid)
				appendPinSidePiece(parts, endpoint)
			}
			return
		}
		try {
			Map bar = endpoints.bar
			Map foot = endpoints.foot
			Map pin = linkFiducialPinModel(limb, index)
			// Cut the fiducial pin in its location from the foot;
			foot.solid = CsgPropertyCarry.inherit(new CSGManifold3d().difference(foot.solid,
				pin.pin.transformed(TransformFactory.nrToCSG(pin.pose))), foot.solid)
			Affine frame = foot.frame
			Map barFace = faceLoft.ordinal(bar, "+X", frame)
			Map pinFace = faceLoft.ordinal(foot, "+Z", frame)
			Polygon barProfile = faceLoft.prepare(bar, barFace, chamfer + loftChamferOffset)
			Polygon pinProfile = faceLoft.prepare(foot, pinFace, chamfer + loftChamferOffset)
			CSG joined = faceLoft.join(foot.solid, bar, barProfile, pinProfile, csgdb)
			joined.getStorage().set("servo-foot-bar-loft", true)
			parts.add(joined)
			appendPinSidePiece(parts, bar)
			Log.debug("Servo foot loft: link=" + index + "; bar face=" + barFace.name + "; pin face=+Z; pin length=" + footPinLength
				+ "; current-link frame; one grouped part")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed final bar/foot loft; retaining bar and foot separately", error)
			for (Map endpoint : endpoints.values()) {
				parts.add(endpoint.solid)
				appendPinSidePiece(parts, endpoint)
			}
		}
	}

	private Map registerHornMountingScrews(DHParameterKinematics limb, int linkNumber) {
		Map pairs = [:]
		try {
			def configuration = limb.getLinkConfiguration(linkNumber)
			def manager = MobileBaseCadManager.get(csgdb, configuration)
			if (manager == null)
				throw new IllegalStateException("Cannot name horn screws without the owning CAD manager for " + limb.getScriptingName())
			int limbIndex = manager.getMobileBase().getAllDHChains().indexOf(limb)
			VitaminLocation horn = configuration.getShaftVitamin()
			Map servoDimensions = Vitamins.getConfiguration(configuration.getElectroMechanicalType(), configuration.getElectroMechanicalSize())
			TransformNR hornPose = horn.getLocation().copy()
			hornPose.setZ(servoMountingScrews.dimension(servoDimensions, "servoShaftSideHeight") / 2)
			Map screwDimensions = Vitamins.getConfiguration(mountingScrewVitaminType, mountingScrewVitaminSize)
			Vector3d towardBar = new Transform().rotZ(-Math.toDegrees(barRotation(limb, linkNumber)))
				.transform(new Vector3d(linkBarOffsetX, 0, 0))
			pairs[horn.getName()] = hornHolderScrews.update(configuration, horn, limb.getScriptingName(), limbIndex, linkNumber,
				mountingScrewVitaminType, mountingScrewVitaminSize, screwDimensions, SERVOhORNCIRCLERad, SERVOhORNCIRCLERHeight,
				hornScrewTipInset, hornScrewAngleDegrees, towardBar, hornPose)
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to register horn mounting screws; retaining existing link geometry", error)
		}
		return pairs
	}

	private Map registerServoMountingScrews(DHParameterKinematics limb, int linkNumber, double servoRotation) {
		Map pairs = [:]
		try {
			def configuration = limb.getLinkConfiguration(linkNumber)
			def servos = configuration.getVitamins().findAll { it.getType() == "hobbyServo" }
			if (servos.isEmpty()) return pairs
			def manager = MobileBaseCadManager.get(csgdb, configuration)
			if (manager == null)
				throw new IllegalStateException("Cannot name mounting screws without the owning CAD manager for " + limb.getScriptingName())
			int limbIndex = manager.getMobileBase().getAllDHChains().indexOf(limb)
			Map screwDimensions = Vitamins.getConfiguration(mountingScrewVitaminType, mountingScrewVitaminSize)
			for (VitaminLocation servo : servos) {
				Map servoDimensions = Vitamins.getConfiguration(servo.getType(), servo.getSize())
				pairs[servo.getName()] = servoMountingScrews.update(configuration, servo, limb.getScriptingName(), limbIndex, linkNumber,
					servoRotation, mountingScrewVitaminType, mountingScrewVitaminSize, servoDimensions, screwDimensions,
					servoCutter.mountingFlangeEdge(servoDimensions), mountingScrewSideClearance,
					mountingScrewAxisZOffset, mountingScrewHeadFaceOffset)
			}
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to register servo mounting screws; retaining servo geometry", error)
		}
		return pairs
	}

	private void configureLimbVitamins(DHParameterKinematics limb) {
		for (int index = 0; index < limb.getNumberOfLinks(); index++) {
			def configuration = limb.getLinkConfiguration(index)
			boolean wasPaused = configuration.isPauseEvents()
			configuration.setPauseEvents(true)
			try {
				boolean changed = false
				def targets = [
					[name: "electroMechanical", vitamin: configuration.getElectroMechanicalVitamin(),
					 type: linkServoVitaminType, size: linkServoVitaminSize, frame: VitaminFrame.previousLinkTip],
					[name: "shaft", vitamin: configuration.getShaftVitamin(),
					 type: linkShaftVitaminType, size: linkShaftVitaminSize, frame: VitaminFrame.LinkOrigin]]
				for (def target : targets) {
					VitaminLocation vitamin = target.vitamin
					if (vitamin == null) {
						vitamin = new VitaminLocation(false, target.name, target.type, target.size, new TransformNR())
						vitamin.setFrame(target.frame)
						configuration.addVitamin(vitamin)
						changed = true
					} else {
						if (vitamin.getType() != target.type) { vitamin.setType(target.type); changed = true }
						if (vitamin.getSize() != target.size) { vitamin.setSize(target.size); changed = true }
						if (vitamin.isScript()) { vitamin.setScript(false); changed = true }
					}
				}
				if (changed)
					Log.debug("Link vitamin selection: limb=" + limb.getScriptingName() + "; link=" + index
						+ "; electroMechanical=" + linkServoVitaminType + "/" + linkServoVitaminSize
						+ "; shaft=" + linkShaftVitaminType + "/" + linkShaftVitaminSize)
			} catch (VirtualMachineError | ThreadDeath fatal) {
				throw fatal
			} catch (Throwable error) {
				servoCutter.reportFailure("Failed to configure vitamins for link " + index, error)
			} finally {
				configuration.setPauseEvents(wasPaused)
			}
		}
	}


	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i, Map<File, CSG> cachedParts) {
		if (!cachedParts.isEmpty()) {
			ArrayList<CSG> parts = new ArrayList<>(cachedParts.values())
			parts.each { LinkCadCacheRuntime.restoreManufacturing(it) }
			LinkCadCacheRuntime.restoreVitamins(d, parts[0].getStorage().getValue("kinematics-cache-vitamins").get())
			LinkCadCacheRuntime.restoreParameters(parts, csgdb)
			return parts
		}
		ArrayList<CSG> parts = generateCad(d, i)
		LinkCadCacheRuntime.prepare(d, i, parts)
		return parts
	}

	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i) {
		configureLimbVitamins(d)
		def conf = d.getLinkConfiguration(i)
		double servoRotation = i == 1 ? 180 : 90
		def servo = Vitamins.getConfiguration(conf.getElectroMechanicalType(), conf.getElectroMechanicalSize())
		double halfHeight = servo.servoShaftSideHeight / 2
		conf.getElectroMechanicalVitamin().getLocation().setZ(
			halfHeight - servo.bottomOfFlangeToTopOfBody + servo.flangeThickness)
		conf.getShaftVitamin().getLocation().setZ(halfHeight)
		Map mountingScrewPairs = registerServoMountingScrews(d, i, servoRotation)
		mountingScrewPairs.putAll(registerHornMountingScrews(d, i))
		Closure connectedBarHeight = { vitamin ->
			def barConfiguration = d.getLinkConfiguration(i == 0 ? 0 : i - 1)
			linkBarHeight(Vitamins.getConfiguration(barConfiguration.getElectroMechanicalType(), barConfiguration.getElectroMechanicalSize()))
		}
		if (i == d.getNumberOfLinks() - 1)
			registerLinkFiducialPin(d, i)
		TransformNR offset = d.getDHStep(i).inverse();
		
		ArrayList<CSG> back =[]

		Affine lastLinkAffine = i==0? d.getRootListener() :d.getListener(i-1);
		Affine manipulator = d.getListener(i);
		
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,false,servoRotation,mountingScrewPairs,connectedBarHeight));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),false,servoRotation,mountingScrewPairs,connectedBarHeight));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),false,servoRotation,mountingScrewPairs,connectedBarHeight));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,true,servoRotation,mountingScrewPairs,connectedBarHeight));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),true,servoRotation,mountingScrewPairs,connectedBarHeight));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),true,servoRotation,mountingScrewPairs,connectedBarHeight));
		for(CSG c:back) {
			if( c!=null && !isServoGeneratedPart(c)) {
				LinkCadCacheRuntime.manufacturing(c, "omit", "purchased")
				c.setIsHole(true);
			}
		}
		appendGeometry(back, "horn mount") { hornMount(conf.getShaftVitamin(), offset, manipulator) }
		appendGeometry(back, "horn trunk cutout") { hornTrunkCutout(conf.getShaftVitamin(), offset, manipulator) }
		appendBodyWithPin(back, conf.getElectroMechanicalVitamin().getName(), halfHeight, lastLinkAffine)
		connectPreviousBar(back, d, i)
		if (i == d.getNumberOfLinks() - 1)
			connectFoot(back, d, i)

		return outputParts(back);
	}

	@Override
	public ArrayList<CSG> generateBody(MobileBase b) {
		for (DHParameterKinematics limb : b.getAllDHChains()) configureLimbVitamins(limb)
		ArrayList<CSG> back =[]
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener(),new TransformNR(),false));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener()));
		for(CSG c:back) {
			if (!isServoGeneratedPart(c))
				LinkCadCacheRuntime.manufacturing(c, "omit", "purchased")
		}
		for(DHParameterKinematics kin:b.getAllDHChains()) {
			CSG limbRoot =new Cube(1).toCSG()
			limbRoot.setManipulator(kin.getRootListener())
			back.add(limbRoot)

		}
		return outputParts(back);
	}
	
	
}

return new myCadGen(csgdb)


