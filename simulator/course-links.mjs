const sharedCourses = new Set(['flat', 'home', 'yard', 'step']);

export function getLaunchCourse() {
  const name = new URLSearchParams(location.search).get('course');
  return sharedCourses.has(name) ? {name, height: name === 'step' ? 18 : undefined} : null;
}

export function updateCourseLinks(name) {
  const nav = document.querySelector('.model-switch');
  const modelLink = nav.querySelector('a');
  const homeLink = document.getElementById('courseHome');
  const next = new URL(modelLink.href);
  const home = new URL(homeLink.href);
  home.searchParams.set('model', nav.dataset.model);
  for (const url of [next, home]) {
    if (sharedCourses.has(name)) url.searchParams.set('course', name);
    else url.searchParams.delete('course');
  }
  modelLink.href = next.href;
  homeLink.href = home.href;
}
