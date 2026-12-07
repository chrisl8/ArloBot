// Map and waypoint names are used as file names and script arguments,
// so only allow characters that are safe in both.
module.exports = (name) =>
  typeof name === 'string' && /^[A-Za-z0-9_][A-Za-z0-9_-]*$/.test(name);
